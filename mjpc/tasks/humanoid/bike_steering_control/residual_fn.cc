// Copyright 2022 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "mjpc/tasks/humanoid/bike_steering_control/bike_steering_control.h"

#include <array>
#include <cassert>
#include <cmath>
#include <string>
#include <tuple>

#include <mujoco/mujoco.h>

#include "mjpc/utilities.h"

namespace mjpc::humanoid {

void HumanoidBikeSteeringControl::ResidualFn2::Residual(const mjModel *model,
                                          const mjData *data,
                                          double *residual) const {
  using namespace trackbike_dyma_detail;

  int start = MotionStartIndex(current_mode_);
  int length = MotionLength(current_mode_);

  double t = std::fmod(data->time, length / kFps);
  double current_index = t * kFps + start;
  int last_key_index = start + length - 1;

  int key_index_0, key_index_1;
  double weight_0, weight_1;
  std::tie(key_index_0, key_index_1, weight_0, weight_1) =
      ComputeInterpolationValues(current_index, last_key_index);

  int counter = 0;

  // ----- 1. Control effort (dim = 23, excluding virtual commands) ----- //
  mju_copy(&residual[counter], data->ctrl, 23);
  counter += 23;

  // ----- 1b. Virtual lean command penalty (LeanCmd, dim = 1) ----- //
  constexpr double kMaxLeanDeg = 25.0;
  int lean_act_id = mj_name2id(model, mjOBJ_ACTUATOR, "lean_command");
  double lean_ctrl = (lean_act_id >= 0) ? data->ctrl[lean_act_id] : 0.0;
  residual[counter] = lean_ctrl;
  counter += 1;

  // ----- 1c. Virtual steer command penalty (SteerCmd, dim = 1) ----- //
  int steer_act_id = mj_name2id(model, mjOBJ_ACTUATOR, "steer_command");
  double steer_ctrl = (steer_act_id >= 0) ? data->ctrl[steer_act_id] : 0.0;
  residual[counter] = steer_ctrl;
  counter += 1;

  // ----- 1d. Bicycle target lean/balance angle (BikeBalance, dim = 2) ----- //
  // Default parameters_[7] (residual_BikeLeanAngle) = 0 deg (perpendicular to ground)
  double target_bike_lean_rad = parameters_[7] * kPi / 180.0;
  double target_sin_roll = std::sin(target_bike_lean_rad);

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  double bike_roll_err = 0.0;
  double bike_roll_vel = 0.0;
  if (bike_id >= 0) {
    const double *bike_quat = data->xquat + 4 * bike_id;
    const double local_y[3] = {0.0, 1.0, 0.0};
    double world_y[3];
    mju_rotVecQuat(world_y, local_y, bike_quat);
    // world_y[2] is sin(roll); 0.0 when bike is perpendicular to ground
    bike_roll_err = target_sin_roll - world_y[2];

    const double *ang_vel_world = data->cvel + 6 * bike_id;
    const double local_x[3] = {1.0, 0.0, 0.0};
    double world_x[3];
    mju_rotVecQuat(world_x, local_x, bike_quat);
    bike_roll_vel = mju_dot3(ang_vel_world, world_x);
  }
  residual[counter] = bike_roll_err;
  residual[counter + 1] = 0.15 * bike_roll_vel;
  counter += 2;

  // ----- 1e. Forward velocity tracking (ForwardVel, dim = 1) ----- //
  double target_speed = parameters_[3];  // residual_AvgVelX in task2.xml
  double actual_forward_vel = 0.0;
  if (bike_id >= 0) {
    const double *bike_quat = data->xquat + 4 * bike_id;
    const double *bike_lin_vel = data->cvel + 6 * bike_id + 3;
    const double local_x[3] = {1.0, 0.0, 0.0};
    double world_x[3];
    mju_rotVecQuat(world_x, local_x, bike_quat);
    actual_forward_vel = mju_dot3(bike_lin_vel, world_x);
  }
  residual[counter] = target_speed - actual_forward_vel;
  counter += 1;

  // ----- 2. Mocap pose tracking ----- //
  double lean_deg =
      (lean_act_id >= 0) ? (lean_ctrl * kMaxLeanDeg) : parameters_[6];
  const double upper_lean_rad = lean_deg * kPi / 180.0;

  auto get_body_mpos = [&](const std::string &body_name, double result[3]) {
    std::string mocap_body_name = "mocap[" + body_name + "]";
    int mocap_body_id = mj_name2id(model, mjOBJ_BODY, mocap_body_name.c_str());
    assert(0 <= mocap_body_id);
    int body_mocapid = model->body_mocapid[mocap_body_id];
    assert(0 <= body_mocapid);

    mju_scl3(result,
             model->key_mpos + model->nmocap * 3 * key_index_0 +
                 3 * body_mocapid,
             weight_0);
    mju_addToScl3(result,
                  model->key_mpos + model->nmocap * 3 * key_index_1 +
                      3 * body_mocapid,
                  weight_1);

    if (IsUpperBodyLeanPart(body_name)) {
      ApplyUpperBodyLean(result, upper_lean_rad);
    }
  };

  auto get_body_sensor_pos = [&](const std::string &body_name,
                                 double result[3]) {
    std::string pos_sensor_name = "tracking_pos[" + body_name + "]";
    double *sensor_pos = SensorByName(model, data, pos_sensor_name.c_str());
    mju_copy3(result, sensor_pos);
  };

  double avg_MposDelta[3] = {data->userdata[0], data->userdata[1], 0.0};

  double QuatRot[4] = {1.0, 0.0, 0.0, 0.0};
  ComputeBikeForwardYawQuat(model, data, parameters_[2] * kPi / 180.0, QuatRot);

  double avg_mpos[3] = {0};
  double avg_sensor_pos[3] = {0};
  int num_body = 0;

  for (int i = 0; i < 16; ++i) {
    const std::string &body_name = BodyName(i);
    double body_mpos[3];
    double body_sensor_pos[3];
    get_body_mpos(body_name, body_mpos);
    mju_rotVecQuat(body_mpos, body_mpos, QuatRot);
    mju_addTo3(body_mpos, avg_MposDelta);
    mju_addTo3(avg_mpos, body_mpos);

    get_body_sensor_pos(body_name, body_sensor_pos);
    mju_addTo3(avg_sensor_pos, body_sensor_pos);
    num_body++;
  }
  mju_scl3(avg_mpos, avg_mpos, 1.0 / num_body);
  mju_scl3(avg_sensor_pos, avg_sensor_pos, 1.0 / num_body);

  mju_zero3(&residual[counter]);
  counter += 3;

  for (int i = 0; i < 16; ++i) {
    const std::string &body_name = BodyName(i);
    double body_mpos[3];
    get_body_mpos(body_name, body_mpos);
    mju_rotVecQuat(body_mpos, body_mpos, QuatRot);
    mju_addTo3(body_mpos, avg_MposDelta);

    double body_sensor_pos[3];
    get_body_sensor_pos(body_name, body_sensor_pos);

    mju_subFrom3(body_mpos, avg_mpos);
    mju_subFrom3(body_sensor_pos, avg_sensor_pos);

    mju_sub3(&residual[counter], body_mpos, body_sensor_pos);
    counter += 3;
  }

  // ----- 3. Steering Wheel 2-Hand Pose Cost (SteerHandPos, dim = 6) ----- //
  // Read target steering angle directly from parameters_[5] (residual_SteerAngle in task2.xml)
  double steer_deg = parameters_[5];
  double target_steer_rad = steer_deg * kPi / 180.0;
  double target_lhand[3], target_rhand[3];
  ComputeSteerGripTargets(model, data, target_steer_rad, target_lhand,
                          target_rhand);

  double *actual_lhand = SensorByName(model, data, "actual_lhand_grip");
  double *actual_rhand = SensorByName(model, data, "actual_rhand_grip");

  mju_sub3(&residual[counter], target_lhand, actual_lhand);
  counter += 3;
  mju_sub3(&residual[counter], target_rhand, actual_rhand);
  counter += 3;

  // ----- 4. Steering Joint Angle Cost (SteerAngle, dim = 1) ----- //
  double *actual_steer_angle = SensorByName(model, data, "steer_joint_pos");
  residual[counter] = target_steer_rad - actual_steer_angle[0];
  counter += 1;

  CheckSensorDim(model, counter);
}

} // namespace mjpc::humanoid