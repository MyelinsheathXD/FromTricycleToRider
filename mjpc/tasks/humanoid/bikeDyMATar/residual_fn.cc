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

#include "mjpc/tasks/humanoid/bikeDyMATar/bikeDyMATar.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <string>
#include <tuple>

#include <mujoco/mujoco.h>

#include "mjpc/utilities.h"

namespace mjpc::humanoid {
namespace {
double WrapAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}
}  // namespace

void BikeDyMATar::ResidualFn2::Residual(const mjModel* model,
                                        const mjData* data,
                                        double* residual) const {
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

  // Read state-machine commands from TransitionLocked
  double target_bike_lean_deg = data->userdata[10];
  double target_speed = data->userdata[11];
  double steer_deg = data->userdata[12];
  bool nav_enabled = (data->userdata[15] >= 0.5);

  int target_body_id = mj_name2id(model, mjOBJ_BODY, "target");
  double target_x = 6.0;
  double target_y = 1.5;
  if (target_body_id >= 0) {
    int target_mocap_id = model->body_mocapid[target_body_id];
    if (target_mocap_id >= 0) {
      target_x = data->mocap_pos[3 * target_mocap_id + 0];
      target_y = data->mocap_pos[3 * target_mocap_id + 1];
    }
  }

  double* front_wheel_pos = SensorByName(model, data, "front_wheel_pos");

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
  // Exact TrackbikeDyMA convention: world_y[2] is sin(roll), 0 when upright.
  double target_sin_roll = std::sin(target_bike_lean_deg * kPi / 180.0);

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  double bike_roll_err = 0.0;
  double bike_roll_vel = 0.0;
  double actual_forward_vel = 0.0;
  double dist_to_target = 0.0;
  double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
  double dir_x = 1.0, dir_y = 0.0;
  double bearing_err = 0.0;

  if (bike_id >= 0) {
    const double* bike_quat = data->xquat + 4 * bike_id;
    const double* ang_vel_world = data->cvel + 6 * bike_id;
    const double* lin_vel_world = data->cvel + 6 * bike_id + 3;

    const double local_x[3] = {1.0, 0.0, 0.0};
    const double local_y[3] = {0.0, 1.0, 0.0};
    double world_x[3], world_y[3];
    mju_rotVecQuat(world_x, local_x, bike_quat);
    mju_rotVecQuat(world_y, local_y, bike_quat);

    bike_roll_err = target_sin_roll - world_y[2];
    bike_roll_vel = mju_dot3(ang_vel_world, world_x);
    actual_forward_vel = mju_dot3(lin_vel_world, world_x);

    double horiz_len = std::max(1e-4, std::hypot(world_x[0], world_x[1]));
    hx = world_x[0] / horiz_len;
    hy = world_x[1] / horiz_len;
    yaw_angle = std::atan2(hy, hx);

    double dx = target_x - front_wheel_pos[0];
    double dy = target_y - front_wheel_pos[1];
    dist_to_target = std::hypot(dx, dy);
    dir_x = (dist_to_target > 1e-4) ? (dx / dist_to_target) : hx;
    dir_y = (dist_to_target > 1e-4) ? (dy / dist_to_target) : hy;
    bearing_err = WrapAngle(std::atan2(dy, dx) - yaw_angle);
  }
  residual[counter] = bike_roll_err;
  residual[counter + 1] = 0.15 * bike_roll_vel;
  counter += 2;

  // ----- 1e. Chase Target Position (TargetChase, dim = 2) ----- //
  // Disabled (0.0) while balancing at startup so bike behaves like TrackbikeDyMA.
  if (!nav_enabled) {
    residual[counter] = 0.0;
    residual[counter + 1] = 0.0;
  } else {
    double lookahead_dist = std::min(dist_to_target, 12.0);
    double carrot_x = front_wheel_pos[0] + lookahead_dist * dir_x;
    double carrot_y = front_wheel_pos[1] + lookahead_dist * dir_y;

    if (std::abs(bearing_err) > 1.31) {
      double turn_sign = (bearing_err >= 0.0) ? 1.0 : -1.0;
      if (std::abs(bearing_err) > 2.88) {
        turn_sign = 1.0;
      }
      double carrot_yaw = yaw_angle + turn_sign * 1.25;
      double carrot_dist = 2.5;
      carrot_x = front_wheel_pos[0] + carrot_dist * std::cos(carrot_yaw);
      carrot_y = front_wheel_pos[1] + carrot_dist * std::sin(carrot_yaw);
    }

    double dist_scale = 1.0 / std::max(1.5, lookahead_dist / 3.0);
    residual[counter] = dist_scale * (front_wheel_pos[0] - carrot_x);
    residual[counter + 1] = dist_scale * (front_wheel_pos[1] - carrot_y);
  }
  counter += 2;

  // ----- 1f. Forward velocity tracking (ForwardVel, dim = 1) ----- //
  residual[counter] = target_speed - actual_forward_vel;
  counter += 1;

  // ----- 2. Mocap pose tracking ----- //
  double lean_deg =
      (lean_act_id >= 0) ? (lean_ctrl * kMaxLeanDeg) : parameters_[6];
  const double upper_lean_rad = lean_deg * kPi / 180.0;

  auto get_body_mpos = [&](const std::string& body_name, double result[3]) {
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

  auto get_body_sensor_pos = [&](const std::string& body_name,
                                 double result[3]) {
    std::string pos_sensor_name = "tracking_pos[" + body_name + "]";
    double* sensor_pos = SensorByName(model, data, pos_sensor_name.c_str());
    mju_copy3(result, sensor_pos);
  };

  double avg_MposDelta[3] = {data->userdata[0], data->userdata[1], 0.0};

  double QuatRot[4] = {1.0, 0.0, 0.0, 0.0};
  ComputeBikeForwardYawQuat(model, data, parameters_[2] * kPi / 180.0, QuatRot);

  double avg_mpos[3] = {0};
  double avg_sensor_pos[3] = {0};
  int num_body = 0;

  for (int i = 0; i < 16; ++i) {
    const std::string& body_name = BodyName(i);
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
    const std::string& body_name = BodyName(i);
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
  double target_steer_rad = steer_deg * kPi / 180.0;
  double target_lhand[3], target_rhand[3];
  ComputeSteerGripTargets(model, data, target_steer_rad, target_lhand,
                          target_rhand);

  double* actual_lhand = SensorByName(model, data, "actual_lhand_grip");
  double* actual_rhand = SensorByName(model, data, "actual_rhand_grip");

  mju_sub3(&residual[counter], target_lhand, actual_lhand);
  counter += 3;
  mju_sub3(&residual[counter], target_rhand, actual_rhand);
  counter += 3;

  // ----- 4. Steering Joint Angle Cost (SteerAngle, dim = 1) ----- //
  double* actual_steer_angle = SensorByName(model, data, "steer_joint_pos");
  residual[counter] = target_steer_rad - actual_steer_angle[0];
  counter += 1;

  CheckSensorDim(model, counter);
}

}  // namespace mjpc::humanoid