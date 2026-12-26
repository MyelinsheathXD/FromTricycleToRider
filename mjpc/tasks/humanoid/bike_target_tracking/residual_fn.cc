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

#include "mjpc/tasks/humanoid/bike_target_tracking/bike_target_tracking.h"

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

void GetBodyWorldVel(const mjModel* model, const mjData* data, int body_id,
                     mjtNum vel[6]) {
  if (body_id >= 0) {
    mj_objectVelocity(model, data, mjOBJ_BODY, body_id, vel, /*flg_local=*/0);
  } else {
    mju_zero(vel, 6);
  }
}
}  // namespace

void HumanoidBikeTargetTracking::ResidualFn2::Residual(const mjModel* model,
                                             const mjData* data,
                                             double* residual) const {
  using namespace bikedyma_tarbreak_detail;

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

  double target_bike_lean_deg = data->userdata[10];
  double target_speed = data->userdata[11];
  double steer_deg = data->userdata[12];
  bool nav_enabled = (data->userdata[15] >= 0.5);
  constexpr double kSteerDeadbandDeg = 1.5;
  constexpr double kSteerFullBiasDeg = 15.0;
  double abs_steer = std::abs(steer_deg);
  double bias_ramp = std::clamp(
      (abs_steer - kSteerDeadbandDeg) /
          (kSteerFullBiasDeg - kSteerDeadbandDeg),
      0.0, 1.0);
  double bias_mag = bias_ramp * bias_ramp * (3.0 - 2.0 * bias_ramp);
  double steer_bias = (steer_deg >= 0.0) ? bias_mag : -bias_mag;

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

  // ----- 1. Control effort + smoothness (delta-u) (dim = 23) ----- //
  constexpr double kControlEffortWeight = 1.0;
  constexpr double kControlDeltaWeight = 3.0;
  constexpr double kArmControlDeltaMultiplier = 2.0;
  constexpr double kInactiveArmEffortMult = 3.5;

  double r_arm_effort_mult =
      1.0 + std::max(0.0, steer_bias) * (kInactiveArmEffortMult - 1.0);
  double l_arm_effort_mult =
      1.0 + std::max(0.0, -steer_bias) * (kInactiveArmEffortMult - 1.0);

  bool has_prev_ctrl = (model->nuserdata >= 40);
  for (int i = 0; i < 23; ++i) {
    double u = data->ctrl[i];
    double du = has_prev_ctrl ? (u - data->userdata[17 + i]) : 0.0;
    double effort_mult = 1.0;
    if (i >= 15 && i <= 18) {
      effort_mult = r_arm_effort_mult;
    } else if (i >= 19 && i <= 22) {
      effort_mult = l_arm_effort_mult;
    }
    double delta_mult = (i >= 15 && i <= 22)
                            ? kArmControlDeltaMultiplier
                            : 1.0;
    residual[counter + i] =
        (kControlEffortWeight * effort_mult) * u +
        kControlDeltaWeight * delta_mult * du;
  }
  counter += 23;

  // ----- 1b. Virtual lean command penalty (LeanCmd, dim = 1) ----- //
  constexpr double kMaxLeanDeg = 25.0;
  int lean_act_id = mj_name2id(model, mjOBJ_ACTUATOR, "lean_command");
  double lean_ctrl = (lean_act_id >= 0) ? data->ctrl[lean_act_id] : 0.0;
  residual[counter] = lean_ctrl;
  counter += 1;

  // ----- 1c. Bicycle target lean/balance angle (BikeBalance, dim = 2) ----- //
  double target_sin_roll = std::sin(target_bike_lean_deg * kPi / 180.0);

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  mjtNum bike_vel[6] = {0};
  double bike_roll_err = 0.0;
  double bike_roll_vel = 0.0;
  double actual_forward_vel = 0.0;
  double dist_to_target = 0.0;
  double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
  double dir_x = 1.0, dir_y = 0.0;
  double bearing_err = 0.0;

  if (bike_id >= 0) {
    const double* bike_quat = data->xquat + 4 * bike_id;
    GetBodyWorldVel(model, data, bike_id, bike_vel);
    const double* ang_vel_world = bike_vel;
    const double* lin_vel_world = bike_vel + 3;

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
  residual[counter + 1] = 0.25 * bike_roll_vel;
  counter += 2;

  // ----- 1d. Chase Target Position (TargetChase, dim = 2) ----- //
  if (!nav_enabled) {
    residual[counter] = 0.0;
    residual[counter + 1] = 0.0;
  } else {
    double lookahead_dist = std::min(dist_to_target, 8.0);
    double carrot_x = front_wheel_pos[0] + lookahead_dist * dir_x;
    double carrot_y = front_wheel_pos[1] + lookahead_dist * dir_y;

    if (std::abs(bearing_err) > 0.785) {
      double turn_sign = (bearing_err >= 0.0) ? 1.0 : -1.0;
      if (std::abs(bearing_err) > 2.88) {
        turn_sign = 1.0;
      }
      double carrot_yaw = yaw_angle + turn_sign * 1.4;
      double carrot_dist = 3.0;
      carrot_x = front_wheel_pos[0] + carrot_dist * std::cos(carrot_yaw);
      carrot_y = front_wheel_pos[1] + carrot_dist * std::sin(carrot_yaw);
      lookahead_dist = carrot_dist;
    }

    double dist_scale = 1.0 / std::max(1.2, lookahead_dist / 3.0);
    residual[counter] = dist_scale * (front_wheel_pos[0] - carrot_x);
    residual[counter + 1] = dist_scale * (front_wheel_pos[1] - carrot_y);
  }
  counter += 2;

  // ----- 1e. Forward velocity tracking (ForwardVel, dim = 1) ----- //
  residual[counter] = target_speed - actual_forward_vel;
  counter += 1;

  // ----- 2. Mocap pose tracking (World-vertical Z-up root rotation + left/right lean) ----- //
  double lean_deg = (lean_act_id >= 0) ? (lean_ctrl * kMaxLeanDeg) : 0.0;
  const double upper_lean_rad = lean_deg * kPi / 180.0;
  constexpr double kMaxSteerBackPitchDeg = 20.0;
  double steer_frac = std::clamp(std::abs(data->userdata[12]) / 50.0, 0.0, 1.0);
  const double pitch_lean_rad =
      -(kMaxSteerBackPitchDeg * steer_frac) * kPi / 180.0;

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

    // Re-enabled from BikeDyMATar: lean upper body left/right (3-arg signature)
    if (IsUpperBodyLeanPart(body_name)) {
      ApplyUpperBodyLean(result, upper_lean_rad, pitch_lean_rad);
    }

    // Pull active elbow mocap target backward (-X), outward (+/-Y), and down (-Z)
    constexpr double kElbowBackX = -0.14;
    constexpr double kElbowOutwardY = 0.15;
    constexpr double kElbowDownZ = -0.05;
    if (body_name == "lelbow" && steer_bias > 0.0) {
      result[0] += kElbowBackX * steer_bias;
      result[1] += kElbowOutwardY * steer_bias;
      result[2] += kElbowDownZ * steer_bias;
    } else if (body_name == "relbow" && steer_bias < 0.0) {
      result[0] += kElbowBackX * (-steer_bias);
      result[1] -= kElbowOutwardY * (-steer_bias);
      result[2] += kElbowDownZ * (-steer_bias);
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
  ComputeBikeForwardYawQuat(model, data, data->userdata[16], QuatRot);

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

  constexpr double kMinHandTrackWeight = 0.3;
  double lhand_track_w =
      1.0 - (1.0 - kMinHandTrackWeight) * std::max(0.0, -steer_bias);
  double rhand_track_w =
      1.0 - (1.0 - kMinHandTrackWeight) * std::max(0.0, steer_bias);

  mju_sub3(&residual[counter], target_lhand, actual_lhand);
  mju_scl3(&residual[counter], &residual[counter], lhand_track_w);
  counter += 3;
  mju_sub3(&residual[counter], target_rhand, actual_rhand);
  mju_scl3(&residual[counter], &residual[counter], rhand_track_w);
  counter += 3;

  // ----- 4. Steering Joint Angle Cost (SteerAngle, dim = 1) ----- //
  double* actual_steer_angle = SensorByName(model, data, "steer_joint_pos");
  residual[counter] = target_steer_rad - actual_steer_angle[0];
  counter += 1;

  // ----- 5. COM Vibration Penalty (ComVib, dim = 3) ----- //
  if (model->nuserdata >= 43) {
    residual[counter + 0] = bike_vel[3] - data->userdata[40];
    residual[counter + 1] = bike_vel[4] - data->userdata[41];
    residual[counter + 2] = bike_vel[5] - data->userdata[42];
  } else {
    residual[counter + 0] = 0.0;
    residual[counter + 1] = 0.0;
    residual[counter + 2] = 0.0;
  }
  counter += 3;

  // ----- 6. Handlebar / Steering Smoothness (SteerVel, dim = 1) ----- //
  int steer_joint_id = mj_name2id(model, mjOBJ_JOINT, "steer_joint");
  double steer_vel = 0.0;
  if (steer_joint_id >= 0) {
    int dof_adr = model->jnt_dofadr[steer_joint_id];
    steer_vel = data->qvel[dof_adr];
  }
  residual[counter] = steer_vel;
  counter += 1;

  // ----- 7. Bike-Trunk-Aligned Elbow Direction (ElbowDir, dim = 2) ----- //
  // Blend commanded and actual steering so the elbow target transitions smoothly.
  double l_elbow_err = 0.0;
  double r_elbow_err = 0.0;
  if (bike_id >= 0) {
    const double* bike_quat = data->xquat + 4 * bike_id;
    double actual_steer_deg = actual_steer_angle[0] * 180.0 / kPi;

    double blended_steer_deg = 0.5 * (steer_deg + actual_steer_deg);
    double eff_left_deg = std::max(0.0, blended_steer_deg);
    double eff_right_deg = std::max(0.0, -blended_steer_deg);

    constexpr double kSteerFullDeg = 40.0;
    double l_lerp = std::clamp(eff_left_deg / kSteerFullDeg, 0.0, 1.0);
    double r_lerp = std::clamp(eff_right_deg / kSteerFullDeg, 0.0, 1.0);

    // Baseline weight keeps elbows from drifting forward toward the front wheel at 0 deg
    constexpr double kBaseWeight = 0.55;
    double l_weight = kBaseWeight + (1.0 - kBaseWeight) * l_lerp;
    double r_weight = kBaseWeight + (1.0 - kBaseWeight) * r_lerp;

    // Left elbow target: lerp from neutral (down/out/slightly back) to rear-wheel LEFT (-x, +y, -z)
    double local_target_l[3] = {
        -0.35 + (-0.75 - (-0.35)) * l_lerp,
        0.55,
        -0.75 + (-0.35 - (-0.75)) * l_lerp,
    };
    mju_normalize3(local_target_l);
    double world_target_l[3];
    mju_rotVecQuat(world_target_l, local_target_l, bike_quat);

    double* lshoulder_pos = SensorByName(model, data, "tracking_pos[lshoulder]");
    double* lelbow_pos = SensorByName(model, data, "tracking_pos[lelbow]");
    double l_vec[3];
    mju_sub3(l_vec, lelbow_pos, lshoulder_pos);
    double l_norm = mju_norm3(l_vec);
    if (l_norm > 1e-4) {
      mju_scl3(l_vec, l_vec, 1.0 / l_norm);
      l_elbow_err = l_weight * (1.0 - mju_dot3(l_vec, world_target_l));
    }

    // Right elbow target: lerp from neutral (down/out/slightly back) to rear-wheel RIGHT (-x, -y, -z)
    double local_target_r[3] = {
        -0.35 + (-0.75 - (-0.35)) * r_lerp,
        -0.55,
        -0.75 + (-0.35 - (-0.75)) * r_lerp,
    };
    mju_normalize3(local_target_r);
    double world_target_r[3];
    mju_rotVecQuat(world_target_r, local_target_r, bike_quat);

    double* rshoulder_pos = SensorByName(model, data, "tracking_pos[rshoulder]");
    double* relbow_pos = SensorByName(model, data, "tracking_pos[relbow]");
    double r_vec[3];
    mju_sub3(r_vec, relbow_pos, rshoulder_pos);
    double r_norm = mju_norm3(r_vec);
    if (r_norm > 1e-4) {
      mju_scl3(r_vec, r_vec, 1.0 / r_norm);
      r_elbow_err = r_weight * (1.0 - mju_dot3(r_vec, world_target_r));
    }
  }
  residual[counter + 0] = l_elbow_err;
  residual[counter + 1] = r_elbow_err;
  counter += 2;

  CheckSensorDim(model, counter);
}

}  // namespace mjpc::humanoid