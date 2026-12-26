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

#include "mjpc/tasks/humanoid/trackbikeDyM/trackbikeDyM.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <string>
#include <tuple>

#include <mujoco/mujoco.h>
#include "mjpc/utilities.h"

namespace {
constexpr double kPi = 3.14159265358979323846;

// Exact steering geometry from trackingbike.xml (front_assembly)
constexpr double kSteerPivot[3] = {0.310, 0.0, 0.720};
constexpr double kSteerAxis[3] = {-0.309017, 0.0, 0.951057};
constexpr double kLeftGripLocal[3] = {-0.039473, 0.216021, 0.193528};
constexpr double kRightGripLocal[3] = {-0.039473, -0.216021, 0.193528};

// Saddle / buttocks pivot for sideways upper-body lean
constexpr double kLeanPivot[3] = {-0.180, 0.0, 0.800};

bool IsUpperBodyLeanPart(const std::string &name) {
  return name == "head" || name == "lelbow" || name == "relbow" ||
         name == "lshoulder" || name == "rshoulder";
}

void ApplyUpperBodyLean(double pos[3], double lean_rad) {
  if (std::abs(lean_rad) < 1e-8) return;
  const double roll_axis[3] = {1.0, 0.0, 0.0};
  double q_lean[4];
  mju_axisAngle2Quat(q_lean, roll_axis, lean_rad);

  double rel[3], rot[3];
  mju_sub3(rel, pos, kLeanPivot);
  mju_rotVecQuat(rot, rel, q_lean);
  mju_add3(pos, kLeanPivot, rot);
}

// Computes a pure-yaw quaternion (up = {0, 0, 1}) aligned with the bike's
// horizontal forward velocity (z = 0). Falls back to the bike's facing
// direction (or parameters yaw) if speed is near zero.
void ComputeBikeForwardYawQuat(const mjModel *model, const mjData *data,
                               double fallback_yaw_rad, double q_out[4]) {
  const double z_axis[3] = {0.0, 0.0, 1.0};
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (bike_id < 0) {
    mju_axisAngle2Quat(q_out, z_axis, fallback_yaw_rad);
    return;
  }

  // In MuJoCo, data->cvel for a body is [wx, wy, wz, vx, vy, vz] in world frame
  const double *bike_lin_vel = data->cvel + 6 * bike_id + 3;
  double fwd[3] = {bike_lin_vel[0], bike_lin_vel[1], 0.0};
  double speed = mju_norm3(fwd);

  double yaw = fallback_yaw_rad;
  if (speed > 0.05) {
    yaw = std::atan2(fwd[1], fwd[0]);
  } else {
    const double *bike_quat = data->xquat + 4 * bike_id;
    const double local_fwd[3] = {1.0, 0.0, 0.0};
    double world_fwd[3];
    mju_rotVecQuat(world_fwd, local_fwd, bike_quat);
    world_fwd[2] = 0.0;
    if (mju_norm3(world_fwd) > 1e-4) {
      yaw = std::atan2(world_fwd[1], world_fwd[0]);
    }
  }

  mju_axisAngle2Quat(q_out, z_axis, yaw);
}

// Computes world positions of left & right steering grips for a given steer angle (rad)
// transformed by the free-joint bicycle's world pose.
void ComputeSteerGripTargets(const mjModel *model, const mjData *data,
                             double steer_angle_rad, double target_lhand[3],
                             double target_rhand[3]) {
  double axis_unit[3] = {kSteerAxis[0], kSteerAxis[1], kSteerAxis[2]};
  mju_normalize3(axis_unit);

  double q_steer[4];
  mju_axisAngle2Quat(q_steer, axis_unit, steer_angle_rad);

  double rot_left[3], rot_right[3];
  mju_rotVecQuat(rot_left, kLeftGripLocal, q_steer);
  mju_rotVecQuat(rot_right, kRightGripLocal, q_steer);

  double local_lhand[3], local_rhand[3];
  mju_add3(local_lhand, kSteerPivot, rot_left);
  mju_add3(local_rhand, kSteerPivot, rot_right);

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (bike_id >= 0) {
    const double *bike_pos = data->xpos + 3 * bike_id;
    const double *bike_quat = data->xquat + 4 * bike_id;
    mju_rotVecQuat(target_lhand, local_lhand, bike_quat);
    mju_rotVecQuat(target_rhand, local_rhand, bike_quat);
    mju_addTo3(target_lhand, bike_pos);
    mju_addTo3(target_rhand, bike_pos);
  } else {
    mju_copy3(target_lhand, local_lhand);
    mju_copy3(target_rhand, local_rhand);
  }
}

// compute interpolation between mocap frames
std::tuple<int, int, double, double> ComputeInterpolationValues(double index,
                                                                int max_index) {
  int index_0 = std::floor(std::clamp(index, 0.0, static_cast<double>(max_index)));
  int index_1 = std::min(index_0 + 1, max_index);

  double weight_1 = std::clamp(index, 0.0, static_cast<double>(max_index)) - index_0;
  double weight_0 = 1.0 - weight_1;

  return {index_0, index_1, weight_0, weight_1};
}

constexpr double kFps = 30.0;

constexpr int kMotionLengths[] = {
    30,   // Bike Stand (default)
    121,  // Jump - CMU-CMU-02-02_04
    154,  // Kick Spin - CMU-CMU-87-87_01
    115,  // Spin Kick - CMU-CMU-88-88_06
    78,   // Cartwheel (1) - CMU-CMU-88-88_07
    145,  // Crouch Flip - CMU-CMU-88-88_08
    188,  // Cartwheel (2) - CMU-CMU-88-88_09
    260,  // Monkey Flip - CMU-CMU-90-90_19
    279,  // Dance - CMU-CMU-103-103_08
    39,   // Run - CMU-CMU-108-108_13
    510,  // Walk - CMU-CMU-137-137_40
    59,   // Walk1
    14,   // Walk2
    14,   // aaboxwalk
    38,   // swordslice
    30,   // walkfMarathon
    34,   // walkBack
    41,   // walkStLeft
    41,   // walkstRight
    68,   // idle
};

int MotionLength(int id) { return kMotionLengths[id]; }

int MotionStartIndex(int id) {
  int start = 0;
  for (int i = 0; i < id; i++) {
    start += MotionLength(i);
  }
  return start;
}

const std::array<std::string, 16> body_names = {
    "pelvis",    "head",      "ltoe",  "rtoe",  "lheel",  "rheel",
    "lknee",     "rknee",     "lhand", "rhand", "lelbow", "relbow",
    "lshoulder", "rshoulder", "lhip",  "rhip",
};

}  // namespace

namespace mjpc::humanoid {

std::string TrackbikeDyM::XmlPath() const {
  return GetModelPath("humanoid/trackbikeDyM/task2.xml");
}
std::string TrackbikeDyM::Name() const { return "TrackbikeDyM"; }

void TrackbikeDyM::ResidualFn2::Residual(const mjModel *model, const mjData *data,
                                         double *residual) const {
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

  // ----- 1. Control effort (dim = 23) ----- //
  mju_copy(&residual[counter], data->ctrl, model->nu);
  counter += model->nu;

  // ----- 2. Mocap pose tracking ----- //
  const double upper_lean_rad = parameters_[6] * kPi / 180.0;

  auto get_body_mpos = [&](const std::string &body_name, double result[3]) {
    std::string mocap_body_name = "mocap[" + body_name + "]";
    int mocap_body_id = mj_name2id(model, mjOBJ_BODY, mocap_body_name.c_str());
    assert(0 <= mocap_body_id);
    int body_mocapid = model->body_mocapid[mocap_body_id];
    assert(0 <= body_mocapid);

    mju_scl3(
        result,
        model->key_mpos + model->nmocap * 3 * key_index_0 + 3 * body_mocapid,
        weight_0);
    mju_addToScl3(
        result,
        model->key_mpos + model->nmocap * 3 * key_index_1 + 3 * body_mocapid,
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

  for (const auto &body_name : body_names) {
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

  // Pos[avg] (dim = 3)
  mju_zero3(&residual[counter]);
  counter += 3;

  // Per-body relative positions (dim = 48; Pos[hand] weight is 0.0 in XML)
  for (const auto &body_name : body_names) {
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
  // parameters_[5] is residual_SteerAngle in degrees
  double target_steer_rad = parameters_[5] * kPi / 180.0;
  double target_lhand[3], target_rhand[3];
  ComputeSteerGripTargets(model, data, target_steer_rad, target_lhand, target_rhand);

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

void TrackbikeDyM::TransitionLocked(mjModel *model, mjData *d) {
  int start = MotionStartIndex(mode);
  int length = MotionLength(mode);

  if (residual_.current_mode_ != mode || d->time == 0.0) {
    residual_.current_mode_ = mode;
    residual_.reference_time_ = d->time;
    residual_.prevkeyframe = start;
  }

  double t = std::fmod(d->time, length / kFps);
  double current_index = t * kFps + start;
  int last_key_index = start + length - 1;

  int key_index_0, key_index_1;
  double weight_0, weight_1;
  std::tie(key_index_0, key_index_1, weight_0, weight_1) =
      ComputeInterpolationValues(current_index, last_key_index);

  // Keep anchor at (0, 0) for the stationary bike
  d->userdata[0] = 0.0;
  d->userdata[1] = 0.0;

  mj_markStack(d);

  mjtNum *mocap_pos_0 = mj_stackAllocNum(d, 3 * model->nmocap);
  mjtNum *mocap_pos_1 = mj_stackAllocNum(d, 3 * model->nmocap);

  mju_scl(mocap_pos_0, model->key_mpos + model->nmocap * 3 * key_index_0,
          weight_0, model->nmocap * 3);
  mju_scl(mocap_pos_1, model->key_mpos + model->nmocap * 3 * key_index_1,
          weight_1, model->nmocap * 3);

  mju_copy(d->mocap_pos, mocap_pos_0, model->nmocap * 3);
  mju_addTo(d->mocap_pos, mocap_pos_1, model->nmocap * 3);

  const double upper_lean_rad = parameters[6] * kPi / 180.0;

  double QuatRot[4] = {1.0, 0.0, 0.0, 0.0};
  double body_mposM[3] = {0.0, 0.0, 0.0};
  ComputeBikeForwardYawQuat(model, d, parameters[2] * kPi / 180.0, QuatRot);

  for (int i = 0; i < model->nmocap; i++) {
    body_mposM[0] = d->mocap_pos[i * 3 + 0];
    body_mposM[1] = d->mocap_pos[i * 3 + 1];
    body_mposM[2] = d->mocap_pos[i * 3 + 2];

    if (IsUpperBodyLeanPart(body_names[i])) {
      ApplyUpperBodyLean(body_mposM, upper_lean_rad);
    }

    mju_rotVecQuat(body_mposM, body_mposM, QuatRot);

    d->mocap_pos[i * 3 + 0] = body_mposM[0] + d->userdata[0];
    d->mocap_pos[i * 3 + 1] = body_mposM[1] + d->userdata[1];
    d->mocap_pos[i * 3 + 2] = body_mposM[2];
  }

  // Update visual debug spheres for the 2 steering wheel hand targets
  double target_steer_rad = parameters[5] * kPi / 180.0;
  double target_lhand[3], target_rhand[3];
  ComputeSteerGripTargets(model, d, target_steer_rad, target_lhand, target_rhand);

  int lhand_body_id = mj_name2id(model, mjOBJ_BODY, "steer_lhand_vis");
  int rhand_body_id = mj_name2id(model, mjOBJ_BODY, "steer_rhand_vis");
  if (lhand_body_id >= 0) {
    mju_copy3(model->body_pos + 3 * lhand_body_id, target_lhand);
  }
  if (rhand_body_id >= 0) {
    mju_copy3(model->body_pos + 3 * rhand_body_id, target_rhand);
  }

  residual_.prevkeyframe = key_index_0;

  mj_freeStack(d);
}
}  // namespace mjpc::humanoid
