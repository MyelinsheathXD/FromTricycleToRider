// Copyright 2026 DeepMind Technologies Limited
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

#include "mjpc/tasks/HumanBikeBalanceStaticMin/HumanBikeBalanceStaticMin.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

// Maximum rate at which the steering target is allowed to change (deg/s)
constexpr double kMaxSteerRateDegPerSec = 150.0;

// Default upper-body midpoint target position in bicycle local coordinates (m)
// Shifted +0.10 m forward (X) and +0.10 m up (Z)
constexpr double kDefaultUpperBikeX = -0.050;
constexpr double kDefaultUpperBikeY = 0.000;
constexpr double kDefaultUpperBikeZ = 1.455;

// Half-distance between left and right shoulder origins (matches XML upper_arm_right/left Y = ±0.17)
constexpr double kShoulderHalfWidth = 0.170;

// Default butt/pelvis midpoint target position in bicycle local coordinates (m)
// Shifted +0.10 m forward (X) and +0.10 m up (Z)
constexpr double kDefaultButtBikeX = -0.080;
constexpr double kDefaultButtBikeY = 0.000;
constexpr double kDefaultButtBikeZ = 0.970;

// Half-distance between left and right butt tracking sites (matches XML butt fromto y = ±0.07)
constexpr double kButtHalfWidth = 0.070;

// Elbow pole target offsets relative to each shoulder in bike local frame (m)
constexpr double kElbowPoleOffsetX = 0.060;
constexpr double kElbowPoleOffsetY = 0.280;  // outward flare target
constexpr double kElbowPoleOffsetZ = -0.160;

// Default low-priority weight for elbow IK flare cost.
// Overridden live by GUI slider: residual_ElbowIKWeight (parameters[7])
constexpr double kDefaultElbowIKWeight = 0.50;

// Saddle/pelvis lean pivot in bicycle local coordinates (shifted +0.10 X, +0.10 Z)
constexpr double kLeanPivotBike[3] = {-0.080, 0.000, 0.900};

// Steering hinge geometry in bicycle local coordinates (matches XML front_assembly)
constexpr double kSteerPivotBike[3] = {0.310, 0.000, 0.720};
constexpr double kSteerAxisBike[3] = {-0.309017, 0.000, 0.951057};

// Hand grip attachment offsets relative to front_assembly origin (matches XML)
constexpr double kRightGripLocal[3] = {-0.039473, -0.216021, 0.193528};
constexpr double kLeftGripLocal[3] = {-0.039473, 0.216021, 0.193528};

// All 23 humanoid hinge joints in exact qpos order
constexpr std::array<const char*, 23> kHumanJointNames = {
    "abdomen_z",       "abdomen_y",       "abdomen_x",
    "hip_x_right",     "hip_z_right",     "hip_y_right",
    "knee_right",      "ankle_y_right",   "ankle_x_right",
    "hip_x_left",      "hip_z_left",      "hip_y_left",
    "knee_left",       "ankle_y_left",    "ankle_x_left",
    "shoulder1_right", "shoulder2_right", "shoulder3_right", "elbow_right",
    "shoulder1_left",  "shoulder2_left",  "shoulder3_left",  "elbow_left"};

// Initial humanoid joint angles (rad) matching the "home" keyframe in XML
constexpr std::array<double, 23> kHumanInitialQpos = {
    0.0,    0.0,    0.0,
    -0.050, -0.280, -1.179, -1.732, -0.628, 0.0,
    -0.050, -0.280, -1.179, -1.732, -0.628, 0.0,
    0.490,  0.041,  0.0,    -1.516,
    0.490,  0.041,  0.0,    -1.516};

// Per-joint position stiffness weights (stiffened spine so arms bend instead of torso collapsing)
constexpr std::array<double, 23> kHumanJointPosWeights = {
    8.00,  // abdomen_z
    4.00,  // abdomen_y (increased to avoid slamming into -75 deg limit)
    8.00,  // abdomen_x (increased to avoid slamming into -45 deg limit)
    3.50,  // hip_x_right
    3.00,  // hip_z_right
    0.50,  // hip_y_right
    3.00,  // knee_right
    2.00,  // ankle_y_right
    2.00,  // ankle_x_right
    3.50,  // hip_x_left
    3.00,  // hip_z_left
    0.50,  // hip_y_left
    3.00,  // knee_left
    2.00,  // ankle_y_left
    2.00,  // ankle_x_left
    0.01,  // shoulder1_right
    0.01,  // shoulder2_right
    0.01,  // shoulder3_right
    0.01,  // elbow_right
    0.01,  // shoulder1_left
    0.01,  // shoulder2_left
    0.01,  // shoulder3_left
    0.01   // elbow_left
};

constexpr std::array<double, 23> kHumanJointVelWeights = {
    0.50, 0.50, 0.55,
    0.25, 0.20, 0.20, 0.20, 0.15, 0.15,
    0.25, 0.20, 0.20, 0.20, 0.15, 0.15,
    0.02, 0.02, 0.02, 0.02,
    0.02, 0.02, 0.02, 0.02};

void ApplyUserRodRollPose(const mjModel* model, mjData* data,
                          double target_rod_deg, bool refresh_kinematics) {
  int jnt_id = mj_name2id(model, mjOBJ_JOINT, "bike_roll_joint");
  if (jnt_id < 0) return;

  int qpos_adr = model->jnt_qposadr[jnt_id];
  int dof_adr = model->jnt_dofadr[jnt_id];

  double target_rad = std::clamp(target_rod_deg * kDegToRad, -0.7854, 0.7854);
  bool changed = std::abs(data->qpos[qpos_adr] - target_rad) > 1e-7;

  data->qpos[qpos_adr] = target_rad;
  data->qvel[dof_adr] = 0.0;
  data->qacc[dof_adr] = 0.0;
  data->qfrc_applied[dof_adr] = 0.0;

  if (changed && refresh_kinematics) {
    mj_kinematics(model, data);
    mj_comPos(model, data);
  }
}

void BikeLocalToWorld(const mjModel* model, const mjData* data,
                      const double local_pos[3], double world_pos[3]) {
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (bike_id < 0) {
    mju_copy3(world_pos, local_pos);
    return;
  }
  const double* p0 = data->xpos + 3 * bike_id;
  const double* R = data->xmat + 9 * bike_id;
  for (int i = 0; i < 3; ++i) {
    world_pos[i] = p0[i] + R[3 * i + 0] * local_pos[0] +
                   R[3 * i + 1] * local_pos[1] + R[3 * i + 2] * local_pos[2];
  }
}

void WorldToBikeLocal(const mjModel* model, const mjData* data,
                      const double world_pos[3], double local_pos[3]) {
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (bike_id < 0) {
    mju_copy3(local_pos, world_pos);
    return;
  }
  const double* p0 = data->xpos + 3 * bike_id;
  const double* R = data->xmat + 9 * bike_id;
  double dx = world_pos[0] - p0[0];
  double dy = world_pos[1] - p0[1];
  double dz = world_pos[2] - p0[2];
  for (int col = 0; col < 3; ++col) {
    local_pos[col] = R[0 + col] * dx + R[3 + col] * dy + R[6 + col] * dz;
  }
}

// Compute handlebar grip target position in bicycle local frame for a given steer angle
void ComputeHandTargetBikeLocal(double target_steer_deg,
                                const double grip_offset_front[3],
                                double target_bike_out[3]) {
  double angle_rad = std::clamp(target_steer_deg, -70.0, 70.0) * kDegToRad;
  double axis[3] = {kSteerAxisBike[0], kSteerAxisBike[1], kSteerAxisBike[2]};
  mju_normalize3(axis);

  double q_steer[4];
  mju_axisAngle2Quat(q_steer, axis, angle_rad);

  double rotated_offset[3];
  mju_rotVecQuat(rotated_offset, grip_offset_front, q_steer);

  target_bike_out[0] = kSteerPivotBike[0] + rotated_offset[0];
  target_bike_out[1] = kSteerPivotBike[1] + rotated_offset[1];
  target_bike_out[2] = kSteerPivotBike[2] + rotated_offset[2];
}

// Build unit quaternion (w, x, y, z) from bike-local roll/pitch/yaw (rad)
void EulerToQuatZYX(double roll_rad, double pitch_rad, double yaw_rad,
                    double quat[4]) {
  double cr = std::cos(0.5 * roll_rad);
  double sr = std::sin(0.5 * roll_rad);
  double cp = std::cos(0.5 * pitch_rad);
  double sp = std::sin(0.5 * pitch_rad);
  double cy = std::cos(0.5 * yaw_rad);
  double sy = std::sin(0.5 * yaw_rad);

  quat[0] = cr * cp * cy + sr * sp * sy;  // w
  quat[1] = sr * cp * cy - cr * sp * sy;  // x
  quat[2] = cr * sp * cy + sr * cp * sy;  // y
  quat[3] = cr * cp * sy - sr * sp * cy;  // z
  mju_normalize4(quat);
}

// Computes desired right & left shoulder positions in bicycle local frame
void ComputeLeanedShoulderTargets(double human_lean_deg,
                                  double human_lean_pitch_deg,
                                  const double base_upper_bike[3],
                                  double right_shoulder_target_out[3],
                                  double left_shoulder_target_out[3]) {
  double lean_roll_rad = std::clamp(human_lean_deg, -40.0, 40.0) * kDegToRad;
  double lean_pitch_rad =
      std::clamp(human_lean_pitch_deg, -40.0, 40.0) * kDegToRad;

  double q_lean[4];
  EulerToQuatZYX(lean_roll_rad, lean_pitch_rad, 0.0, q_lean);

  auto rotate_around_pivot = [&](double y_offset, double out[3]) {
    double r_base[3] = {
        base_upper_bike[0] - kLeanPivotBike[0],
        (base_upper_bike[1] + y_offset) - kLeanPivotBike[1],
        base_upper_bike[2] - kLeanPivotBike[2]};
    double r_rot[3];
    mju_rotVecQuat(r_rot, r_base, q_lean);
    out[0] = kLeanPivotBike[0] + r_rot[0];
    out[1] = kLeanPivotBike[1] + r_rot[1];
    out[2] = kLeanPivotBike[2] + r_rot[2];
  };

  rotate_around_pivot(-kShoulderHalfWidth, right_shoulder_target_out);
  rotate_around_pivot(kShoulderHalfWidth, left_shoulder_target_out);
}

// Computes outward elbow pole targets in bicycle local frame (rotates with rider lean)
void ComputeElbowPoleTargets(double human_lean_deg,
                             double human_lean_pitch_deg,
                             const double right_shoulder_target_bike[3],
                             const double left_shoulder_target_bike[3],
                             double right_elbow_target_out[3],
                             double left_elbow_target_out[3]) {
  double lean_roll_rad = std::clamp(human_lean_deg, -40.0, 40.0) * kDegToRad;
  double lean_pitch_rad =
      std::clamp(human_lean_pitch_deg, -40.0, 40.0) * kDegToRad;

  double q_lean[4];
  EulerToQuatZYX(lean_roll_rad, lean_pitch_rad, 0.0, q_lean);

  double right_off_local[3] = {kElbowPoleOffsetX, -kElbowPoleOffsetY, kElbowPoleOffsetZ};
  double left_off_local[3] = {kElbowPoleOffsetX, kElbowPoleOffsetY, kElbowPoleOffsetZ};

  double right_off_rot[3], left_off_rot[3];
  mju_rotVecQuat(right_off_rot, right_off_local, q_lean);
  mju_rotVecQuat(left_off_rot, left_off_local, q_lean);

  for (int i = 0; i < 3; ++i) {
    right_elbow_target_out[i] = right_shoulder_target_bike[i] + right_off_rot[i];
    left_elbow_target_out[i] = left_shoulder_target_bike[i] + left_off_rot[i];
  }
}

// Computes desired right & left butt positions in bicycle local frame (follows roll & pitch lean)
void ComputeLeanedButtTargets(double human_lean_deg,
                              double human_lean_pitch_deg,
                              double right_butt_target_out[3],
                              double left_butt_target_out[3]) {
  double lean_roll_rad = std::clamp(human_lean_deg, -40.0, 40.0) * kDegToRad;
  double lean_pitch_rad =
      std::clamp(human_lean_pitch_deg, -40.0, 40.0) * kDegToRad;

  double q_lean[4];
  EulerToQuatZYX(lean_roll_rad, lean_pitch_rad, 0.0, q_lean);

  auto rotate_around_pivot = [&](double y_offset, double out[3]) {
    double r_base[3] = {
        kDefaultButtBikeX - kLeanPivotBike[0],
        (kDefaultButtBikeY + y_offset) - kLeanPivotBike[1],
        kDefaultButtBikeZ - kLeanPivotBike[2]};
    double r_rot[3];
    mju_rotVecQuat(r_rot, r_base, q_lean);
    out[0] = kLeanPivotBike[0] + r_rot[0];
    out[1] = kLeanPivotBike[1] + r_rot[1];
    out[2] = kLeanPivotBike[2] + r_rot[2];
  };

  rotate_around_pivot(-kButtHalfWidth, right_butt_target_out);
  rotate_around_pivot(kButtHalfWidth, left_butt_target_out);
}

void SetMocapTargetBikeLocal(const mjModel* model, mjData* data,
                             const char* body_name,
                             const double local_pos[3]) {
  int body_id = mj_name2id(model, mjOBJ_BODY, body_name);
  if (body_id < 0) return;
  int mocap_id = model->body_mocapid[body_id];
  if (mocap_id < 0) return;

  double world_pos[3];
  BikeLocalToWorld(model, data, local_pos, world_pos);
  mju_copy3(data->mocap_pos + 3 * mocap_id, world_pos);
}

void UpdateShoulderTargetMocapVisuals(const mjModel* model, mjData* data,
                                      const double right_target_bike[3],
                                      const double left_target_bike[3]) {
  SetMocapTargetBikeLocal(model, data, "right_shoulder_target_vis", right_target_bike);
  SetMocapTargetBikeLocal(model, data, "left_shoulder_target_vis", left_target_bike);
}

void UpdateElbowTargetMocapVisuals(const mjModel* model, mjData* data,
                                   const double right_target_bike[3],
                                   const double left_target_bike[3]) {
  SetMocapTargetBikeLocal(model, data, "right_elbow_target_vis", right_target_bike);
  SetMocapTargetBikeLocal(model, data, "left_elbow_target_vis", left_target_bike);
}

void UpdateHandTargetMocapVisuals(const mjModel* model, mjData* data,
                                  const double right_target_bike[3],
                                  const double left_target_bike[3]) {
  SetMocapTargetBikeLocal(model, data, "right_hand_target_vis", right_target_bike);
  SetMocapTargetBikeLocal(model, data, "left_hand_target_vis", left_target_bike);
}

void UpdateButtTargetMocapVisuals(const mjModel* model, mjData* data,
                                  const double right_target_bike[3],
                                  const double left_target_bike[3]) {
  SetMocapTargetBikeLocal(model, data, "right_butt_target_vis", right_target_bike);
  SetMocapTargetBikeLocal(model, data, "left_butt_target_vis", left_target_bike);
}

}  // namespace

std::string HumanBikeBalanceStaticMin::XmlPath() const {
  return GetModelPath("HumanBikeBalanceStaticMin/task.xml");
}

std::string HumanBikeBalanceStaticMin::Name() const {
  return "HumanBikeBalanceStaticMin";
}

void HumanBikeBalanceStaticMin::TransitionLocked(mjModel* model, mjData* data) {
  double raw_target_steer_deg = (parameters.size() > 0) ? parameters[0] : 0.0;

  // Rate-limit steering command transitions so large jumps stay solvable for iLQG
  if (data->time < model->opt.timestep * 2.0) {
    smoothed_steer_deg_ = raw_target_steer_deg;
  } else {
    double max_step = kMaxSteerRateDegPerSec * model->opt.timestep;
    double err = raw_target_steer_deg - smoothed_steer_deg_;
    smoothed_steer_deg_ += std::clamp(err, -max_step, max_step);
  }
  double target_steer_deg = smoothed_steer_deg_;

  if (parameters.size() > 1) {
    ApplyUserRodRollPose(model, data, parameters[1], /*refresh_kinematics=*/false);
  }
  double human_lean_deg = (parameters.size() > 2) ? parameters[2] : 0.0;
  double human_lean_pitch_deg = (parameters.size() > 3) ? parameters[3] : 0.0;
  double base_upper_bike[3] = {
      (parameters.size() > 4) ? parameters[4] : kDefaultUpperBikeX,
      (parameters.size() > 5) ? parameters[5] : kDefaultUpperBikeY,
      (parameters.size() > 6) ? parameters[6] : kDefaultUpperBikeZ};

  double right_shoulder_target_bike[3], left_shoulder_target_bike[3];
  ComputeLeanedShoulderTargets(human_lean_deg, human_lean_pitch_deg,
                               base_upper_bike, right_shoulder_target_bike,
                               left_shoulder_target_bike);
  UpdateShoulderTargetMocapVisuals(model, data, right_shoulder_target_bike,
                                   left_shoulder_target_bike);

  double right_elbow_target_bike[3], left_elbow_target_bike[3];
  ComputeElbowPoleTargets(human_lean_deg, human_lean_pitch_deg,
                          right_shoulder_target_bike, left_shoulder_target_bike,
                          right_elbow_target_bike, left_elbow_target_bike);
  UpdateElbowTargetMocapVisuals(model, data, right_elbow_target_bike,
                                left_elbow_target_bike);

  double right_butt_target_bike[3], left_butt_target_bike[3];
  ComputeLeanedButtTargets(human_lean_deg, human_lean_pitch_deg,
                           right_butt_target_bike, left_butt_target_bike);
  UpdateButtTargetMocapVisuals(model, data, right_butt_target_bike,
                               left_butt_target_bike);

  double right_hand_target_bike[3], left_hand_target_bike[3];
  ComputeHandTargetBikeLocal(target_steer_deg, kRightGripLocal,
                             right_hand_target_bike);
  ComputeHandTargetBikeLocal(target_steer_deg, kLeftGripLocal,
                             left_hand_target_bike);
  UpdateHandTargetMocapVisuals(model, data, right_hand_target_bike,
                               left_hand_target_bike);
}

void HumanBikeBalanceStaticMin::ResidualFn::Residual(const mjModel* model,
                                                     const mjData* data,
                                                     double* residual) const {
  double target_steer_deg = (parameters_.size() > 0) ? parameters_[0] : 0.0;
  double target_rod_deg = (parameters_.size() > 1) ? parameters_[1] : 0.0;
  double human_lean_deg = (parameters_.size() > 2) ? parameters_[2] : 0.0;
  double human_lean_pitch_deg = (parameters_.size() > 3) ? parameters_[3] : 0.0;
  double base_upper_bike[3] = {
      (parameters_.size() > 4) ? parameters_[4] : kDefaultUpperBikeX,
      (parameters_.size() > 5) ? parameters_[5] : kDefaultUpperBikeY,
      (parameters_.size() > 6) ? parameters_[6] : kDefaultUpperBikeZ};
  double elbow_ik_weight =
      (parameters_.size() > 7) ? parameters_[7] : kDefaultElbowIKWeight;

  ApplyUserRodRollPose(model, const_cast<mjData*>(data), target_rod_deg,
                       /*refresh_kinematics=*/true);

  double right_shoulder_target_bike[3], left_shoulder_target_bike[3];
  ComputeLeanedShoulderTargets(human_lean_deg, human_lean_pitch_deg,
                               base_upper_bike, right_shoulder_target_bike,
                               left_shoulder_target_bike);
  UpdateShoulderTargetMocapVisuals(model, const_cast<mjData*>(data),
                                   right_shoulder_target_bike,
                                   left_shoulder_target_bike);

  double right_elbow_target_bike[3], left_elbow_target_bike[3];
  ComputeElbowPoleTargets(human_lean_deg, human_lean_pitch_deg,
                          right_shoulder_target_bike, left_shoulder_target_bike,
                          right_elbow_target_bike, left_elbow_target_bike);
  UpdateElbowTargetMocapVisuals(model, const_cast<mjData*>(data),
                                right_elbow_target_bike,
                                left_elbow_target_bike);

  double right_butt_target_bike[3], left_butt_target_bike[3];
  ComputeLeanedButtTargets(human_lean_deg, human_lean_pitch_deg,
                           right_butt_target_bike, left_butt_target_bike);
  UpdateButtTargetMocapVisuals(model, const_cast<mjData*>(data),
                               right_butt_target_bike,
                               left_butt_target_bike);

  double right_hand_target_bike[3], left_hand_target_bike[3];
  ComputeHandTargetBikeLocal(target_steer_deg, kRightGripLocal,
                             right_hand_target_bike);
  ComputeHandTargetBikeLocal(target_steer_deg, kLeftGripLocal,
                             left_hand_target_bike);
  UpdateHandTargetMocapVisuals(model, const_cast<mjData*>(data),
                               right_hand_target_bike, left_hand_target_bike);

  int counter = 0;

  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_x = SensorByName(model, data, "chassis_x");
  double* chassis_y = SensorByName(model, data, "chassis_y");
  double* chassis_up = SensorByName(model, data, "chassis_up");

  auto to_bike_vel = [&](const double* vel_world, double vel_bike_out[3]) {
    vel_bike_out[0] = vel_world[0] * chassis_x[0] + vel_world[1] * chassis_x[1] +
                      vel_world[2] * chassis_x[2];
    vel_bike_out[1] = vel_world[0] * chassis_y[0] + vel_world[1] * chassis_y[1] +
                      vel_world[2] * chassis_y[2];
    vel_bike_out[2] = vel_world[0] * chassis_up[0] + vel_world[1] * chassis_up[1] +
                      vel_world[2] * chassis_up[2];
  };

  // 1. Hand-to-target position tracking to drive steering wheel (6 residuals: R xyz, L xyz)
  double* right_hand_world = SensorByName(model, data, "right_hand_pos");
  double* right_hand_vel = SensorByName(model, data, "right_hand_vel");
  double* left_hand_world = SensorByName(model, data, "left_hand_pos");
  double* left_hand_vel = SensorByName(model, data, "left_hand_vel");

  double right_hand_bike[3], left_hand_bike[3];
  WorldToBikeLocal(model, data, right_hand_world, right_hand_bike);
  WorldToBikeLocal(model, data, left_hand_world, left_hand_bike);

  double right_vel_bike[3], left_vel_bike[3];
  to_bike_vel(right_hand_vel, right_vel_bike);
  to_bike_vel(left_hand_vel, left_vel_bike);

  constexpr double kHandPosGain = 90.0;
  constexpr double kHandVelGain = 8.0;

  for (int axis = 0; axis < 3; ++axis) {
    residual[counter++] =
        kHandPosGain * (right_hand_bike[axis] - right_hand_target_bike[axis]) +
        kHandVelGain * right_vel_bike[axis];
  }
  for (int axis = 0; axis < 3; ++axis) {
    residual[counter++] =
        kHandPosGain * (left_hand_bike[axis] - left_hand_target_bike[axis]) +
        kHandVelGain * left_vel_bike[axis];
  }

  // 2. Centroid + Relative Pose Tracking for Rider Body (21 residuals total: 3 centroid + 18 relative)
  double* right_shoulder_world = SensorByName(model, data, "right_shoulder_pos");
  double* right_shoulder_vel = SensorByName(model, data, "right_shoulder_vel");
  double* left_shoulder_world = SensorByName(model, data, "left_shoulder_pos");
  double* left_shoulder_vel = SensorByName(model, data, "left_shoulder_vel");

  double* right_elbow_world = SensorByName(model, data, "right_elbow_pos");
  double* left_elbow_world = SensorByName(model, data, "left_elbow_pos");

  double* right_butt_world = SensorByName(model, data, "right_butt_pos");
  double* right_butt_vel = SensorByName(model, data, "right_butt_vel");
  double* left_butt_world = SensorByName(model, data, "left_butt_pos");
  double* left_butt_vel = SensorByName(model, data, "left_butt_vel");

  double right_shoulder_bike[3], left_shoulder_bike[3];
  double right_elbow_bike[3], left_elbow_bike[3];
  double right_butt_bike[3], left_butt_bike[3];

  WorldToBikeLocal(model, data, right_shoulder_world, right_shoulder_bike);
  WorldToBikeLocal(model, data, left_shoulder_world, left_shoulder_bike);
  WorldToBikeLocal(model, data, right_elbow_world, right_elbow_bike);
  WorldToBikeLocal(model, data, left_elbow_world, left_elbow_bike);
  WorldToBikeLocal(model, data, right_butt_world, right_butt_bike);
  WorldToBikeLocal(model, data, left_butt_world, left_butt_bike);

  double right_shoulder_vel_bike[3], left_shoulder_vel_bike[3];
  double right_butt_vel_bike[3], left_butt_vel_bike[3];
  to_bike_vel(right_shoulder_vel, right_shoulder_vel_bike);
  to_bike_vel(left_shoulder_vel, left_shoulder_vel_bike);
  to_bike_vel(right_butt_vel, right_butt_vel_bike);
  to_bike_vel(left_butt_vel, left_butt_vel_bike);

  constexpr int kNumBodyMarkers = 6;
  const double* marker_tgt[kNumBodyMarkers] = {
      right_shoulder_target_bike, left_shoulder_target_bike,
      right_elbow_target_bike,    left_elbow_target_bike,
      right_butt_target_bike,     left_butt_target_bike};
  const double* marker_act[kNumBodyMarkers] = {
      right_shoulder_bike, left_shoulder_bike,
      right_elbow_bike,    left_elbow_bike,
      right_butt_bike,     left_butt_bike};

  double avg_tgt[3] = {0.0, 0.0, 0.0};
  double avg_act[3] = {0.0, 0.0, 0.0};
  for (int m = 0; m < kNumBodyMarkers; ++m) {
    mju_addTo3(avg_tgt, marker_tgt[m]);
    mju_addTo3(avg_act, marker_act[m]);
  }
  mju_scl3(avg_tgt, avg_tgt, 1.0 / kNumBodyMarkers);
  mju_scl3(avg_act, avg_act, 1.0 / kNumBodyMarkers);

  double avg_vel[3] = {0.0, 0.0, 0.0};
  for (int axis = 0; axis < 3; ++axis) {
    avg_vel[axis] = 0.25 * (right_shoulder_vel_bike[axis] + left_shoulder_vel_bike[axis] +
                            right_butt_vel_bike[axis] + left_butt_vel_bike[axis]);
  }

  // 2a. Rider Centroid Residual (3 residuals: x, y, z)
  constexpr double kCentroidPosGain[3] = {70.0, 90.0, 80.0};
  constexpr double kCentroidVelGain[3] = {6.0, 8.0, 6.0};
  for (int axis = 0; axis < 3; ++axis) {
    residual[counter++] =
        kCentroidPosGain[axis] * (avg_act[axis] - avg_tgt[axis]) +
        kCentroidVelGain[axis] * avg_vel[axis];
  }

  double steer_abs_deg = std::abs(target_steer_deg);
  double shoulder_scale = 1.0;
  if (steer_abs_deg > 20.0) {
    shoulder_scale = std::clamp(1.0 - (steer_abs_deg - 20.0) / 80.0, 0.35, 1.0);
  }

  // 2b. Relative-to-Centroid Pose Residuals (18 residuals: R/L shoulder, R/L elbow, R/L butt)
  constexpr double kRelShoulderPosGain[3] = {90.0, 120.0, 100.0};
  constexpr double kRelShoulderVelGain[3] = {8.0, 10.0, 8.0};
  for (int axis = 0; axis < 3; ++axis) {
    double rel_tgt = right_shoulder_target_bike[axis] - avg_tgt[axis];
    double rel_act = right_shoulder_bike[axis] - avg_act[axis];
    double rel_vel = right_shoulder_vel_bike[axis] - avg_vel[axis];
    residual[counter++] = shoulder_scale * kRelShoulderPosGain[axis] * (rel_act - rel_tgt) +
                          kRelShoulderVelGain[axis] * rel_vel;
  }
  for (int axis = 0; axis < 3; ++axis) {
    double rel_tgt = left_shoulder_target_bike[axis] - avg_tgt[axis];
    double rel_act = left_shoulder_bike[axis] - avg_act[axis];
    double rel_vel = left_shoulder_vel_bike[axis] - avg_vel[axis];
    residual[counter++] = shoulder_scale * kRelShoulderPosGain[axis] * (rel_act - rel_tgt) +
                          kRelShoulderVelGain[axis] * rel_vel;
  }

  constexpr double kElbowIKBaseGain = 4.0;
  double w_elbow = std::max(0.0, elbow_ik_weight) * kElbowIKBaseGain;
  const double elbow_axis_scale[3] = {0.1, 1.0, 0.4};
  for (int axis = 0; axis < 3; ++axis) {
    double rel_tgt = right_elbow_target_bike[axis] - avg_tgt[axis];
    double rel_act = right_elbow_bike[axis] - avg_act[axis];
    residual[counter++] = w_elbow * elbow_axis_scale[axis] * (rel_act - rel_tgt);
  }
  for (int axis = 0; axis < 3; ++axis) {
    double rel_tgt = left_elbow_target_bike[axis] - avg_tgt[axis];
    double rel_act = left_elbow_bike[axis] - avg_act[axis];
    residual[counter++] = w_elbow * elbow_axis_scale[axis] * (rel_act - rel_tgt);
  }

  constexpr double kRelButtPosGain[3] = {50.0, 60.0, 50.0};
  constexpr double kRelButtVelGain[3] = {4.0, 5.0, 4.0};
  for (int axis = 0; axis < 3; ++axis) {
    double rel_tgt = right_butt_target_bike[axis] - avg_tgt[axis];
    double rel_act = right_butt_bike[axis] - avg_act[axis];
    double rel_vel = right_butt_vel_bike[axis] - avg_vel[axis];
    residual[counter++] = kRelButtPosGain[axis] * (rel_act - rel_tgt) +
                          kRelButtVelGain[axis] * rel_vel;
  }
  for (int axis = 0; axis < 3; ++axis) {
    double rel_tgt = left_butt_target_bike[axis] - avg_tgt[axis];
    double rel_act = left_butt_bike[axis] - avg_act[axis];
    double rel_vel = left_butt_vel_bike[axis] - avg_vel[axis];
    residual[counter++] = kRelButtPosGain[axis] * (rel_act - rel_tgt) +
                          kRelButtVelGain[axis] * rel_vel;
  }

  // 3. Keep pelvis & legs coplanar/symmetric with the bicycle frame (4 residuals)
  auto body_bike_lat = [&](const char* body_name) -> double {
    int id = mj_name2id(model, mjOBJ_BODY, body_name);
    if (id < 0) return 0.0;
    const double* p = data->xpos + 3 * id;
    return (p[0] - chassis_pos[0]) * chassis_y[0] +
           (p[1] - chassis_pos[1]) * chassis_y[1] +
           (p[2] - chassis_pos[2]) * chassis_y[2];
  };

  double pelvis_lat = body_bike_lat("pelvis");
  double thigh_lat_sum =
      body_bike_lat("thigh_right") + body_bike_lat("thigh_left");
  double shin_lat_sum =
      body_bike_lat("shin_right") + body_bike_lat("shin_left");

  double hip_yr_rad = 0.0, hip_yl_rad = 0.0;
  int id_r = mj_name2id(model, mjOBJ_JOINT, "hip_y_right");
  int id_l = mj_name2id(model, mjOBJ_JOINT, "hip_y_left");
  if (id_r >= 0) hip_yr_rad = data->qpos[model->jnt_qposadr[id_r]];
  if (id_l >= 0) hip_yl_rad = data->qpos[model->jnt_qposadr[id_l]];

  residual[counter++] = 4.0 * (hip_yr_rad - hip_yl_rad);
  residual[counter++] = 30.0 * pelvis_lat;
  residual[counter++] = 10.0 * thigh_lat_sum;
  residual[counter++] = 10.0 * shin_lat_sum;

  // 4. Joint posture residuals (23 residuals)
  for (size_t i = 0; i < kHumanJointNames.size(); ++i) {
    int jnt_id = mj_name2id(model, mjOBJ_JOINT, kHumanJointNames[i]);
    double r_jnt = 0.0;
    if (jnt_id >= 0) {
      int qpos_adr = model->jnt_qposadr[jnt_id];
      int dof_adr = model->jnt_dofadr[jnt_id];
      double q_err = data->qpos[qpos_adr] - kHumanInitialQpos[i];
      double q_vel = data->qvel[dof_adr];
      r_jnt = kHumanJointPosWeights[i] * q_err +
              kHumanJointVelWeights[i] * q_vel;
    }
    residual[counter++] = r_jnt;
  }

  // 5. Actuator effort damping (24 residuals)
  for (int i = 0; i < 24; ++i) {
    double u = (model->nu > i) ? data->ctrl[i] : 0.0;
    residual[counter++] = 0.15 * u;
  }

  // 6. Direct steering-angle tracking residual (1 residual)
  double steer_act_rad = *SensorByName(model, data, "steer_angle");
  double steer_tgt_rad = std::clamp(target_steer_deg, -70.0, 70.0) * kDegToRad;
  double steer_vel = *SensorByName(model, data, "steer_vel");
  residual[counter++] = 40.0 * (steer_act_rad - steer_tgt_rad) + 3.0 * steer_vel;

  // ==================== 0.1s DEBUG TELEMETRY LOG ====================
  thread_local double last_log_time = -1.0;
  if (data->time < last_log_time) {
    last_log_time = -1.0;
  }
  if (data->time - last_log_time >= 0.1) {
    last_log_time = data->time;

    double steer_act_deg = steer_act_rad * kRadToDeg;
    auto get_q = [&](const char* name) -> double {
      int id = mj_name2id(model, mjOBJ_JOINT, name);
      return (id >= 0) ? data->qpos[model->jnt_qposadr[id]] * kRadToDeg : 0.0;
    };

    double abd_y = get_q("abdomen_y");
    double abd_z = get_q("abdomen_z");
    double abd_x = get_q("abdomen_x");
    double hip_yr = get_q("hip_y_right");
    double hip_yl = get_q("hip_y_left");

    std::printf(
        "\n[t=%.2fs] steer(cmd/act)=%.1f/%.1f deg | rod=%.1f | lean(roll/pitch)=%.1f/%.1f | elbow_w=%.2f | shld_s=%.2f\n"
        "  CENTROID tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f)\n"
        "  R_SHLD tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f) vel=(% .2f,% .2f,% .2f)\n"
        "  L_SHLD tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f) vel=(% .2f,% .2f,% .2f)\n"
        "  R_ELBW tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f)\n"
        "  L_ELBW tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f)\n"
        "  R_BUTT tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f) vel=(% .2f,% .2f,% .2f)\n"
        "  L_BUTT tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f) vel=(% .2f,% .2f,% .2f)\n"
        "  R_HAND tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f)\n"
        "  L_HAND tgt=(% .3f,% .3f,% .3f) act=(% .3f,% .3f,% .3f) err=(% .3f,% .3f,% .3f)\n"
        "  JOINTS(deg): abd(y/z/x)=% .1f/% .1f/% .1f | hip_y(R/L)=% .1f/% .1f\n"
        "  CTRL: abd(y/z/x)=% .2f/% .2f/% .2f | hip_y(R/L)=% .2f/% .2f\n",
        data->time, target_steer_deg, steer_act_deg, target_rod_deg,
        human_lean_deg, human_lean_pitch_deg, elbow_ik_weight, shoulder_scale,
        avg_tgt[0], avg_tgt[1], avg_tgt[2],
        avg_act[0], avg_act[1], avg_act[2],
        avg_act[0] - avg_tgt[0], avg_act[1] - avg_tgt[1], avg_act[2] - avg_tgt[2],
        right_shoulder_target_bike[0], right_shoulder_target_bike[1], right_shoulder_target_bike[2],
        right_shoulder_bike[0], right_shoulder_bike[1], right_shoulder_bike[2],
        right_shoulder_bike[0] - right_shoulder_target_bike[0],
        right_shoulder_bike[1] - right_shoulder_target_bike[1],
        right_shoulder_bike[2] - right_shoulder_target_bike[2],
        right_shoulder_vel_bike[0], right_shoulder_vel_bike[1], right_shoulder_vel_bike[2],
        left_shoulder_target_bike[0], left_shoulder_target_bike[1], left_shoulder_target_bike[2],
        left_shoulder_bike[0], left_shoulder_bike[1], left_shoulder_bike[2],
        left_shoulder_bike[0] - left_shoulder_target_bike[0],
        left_shoulder_bike[1] - left_shoulder_target_bike[1],
        left_shoulder_bike[2] - left_shoulder_target_bike[2],
        left_shoulder_vel_bike[0], left_shoulder_vel_bike[1], left_shoulder_vel_bike[2],
        right_elbow_target_bike[0], right_elbow_target_bike[1], right_elbow_target_bike[2],
        right_elbow_bike[0], right_elbow_bike[1], right_elbow_bike[2],
        right_elbow_bike[0] - right_elbow_target_bike[0],
        right_elbow_bike[1] - right_elbow_target_bike[1],
        right_elbow_bike[2] - right_elbow_target_bike[2],
        left_elbow_target_bike[0], left_elbow_target_bike[1], left_elbow_target_bike[2],
        left_elbow_bike[0], left_elbow_bike[1], left_elbow_bike[2],
        left_elbow_bike[0] - left_elbow_target_bike[0],
        left_elbow_bike[1] - left_elbow_target_bike[1],
        left_elbow_bike[2] - left_elbow_target_bike[2],
        right_butt_target_bike[0], right_butt_target_bike[1], right_butt_target_bike[2],
        right_butt_bike[0], right_butt_bike[1], right_butt_bike[2],
        right_butt_bike[0] - right_butt_target_bike[0],
        right_butt_bike[1] - right_butt_target_bike[1],
        right_butt_bike[2] - right_butt_target_bike[2],
        right_butt_vel_bike[0], right_butt_vel_bike[1], right_butt_vel_bike[2],
        left_butt_target_bike[0], left_butt_target_bike[1], left_butt_target_bike[2],
        left_butt_bike[0], left_butt_bike[1], left_butt_bike[2],
        left_butt_bike[0] - left_butt_target_bike[0],
        left_butt_bike[1] - left_butt_target_bike[1],
        left_butt_bike[2] - left_butt_target_bike[2],
        left_butt_vel_bike[0], left_butt_vel_bike[1], left_butt_vel_bike[2],
        right_hand_target_bike[0], right_hand_target_bike[1], right_hand_target_bike[2],
        right_hand_bike[0], right_hand_bike[1], right_hand_bike[2],
        right_hand_bike[0] - right_hand_target_bike[0],
        right_hand_bike[1] - right_hand_target_bike[1],
        right_hand_bike[2] - right_hand_target_bike[2],
        left_hand_target_bike[0], left_hand_target_bike[1], left_hand_target_bike[2],
        left_hand_bike[0], left_hand_bike[1], left_hand_bike[2],
        left_hand_bike[0] - left_hand_target_bike[0],
        left_hand_bike[1] - left_hand_target_bike[1],
        left_hand_bike[2] - left_hand_target_bike[2],
        abd_y, abd_z, abd_x, hip_yr, hip_yl,
        (model->nu > 0 ? data->ctrl[0] : 0.0),
        (model->nu > 1 ? data->ctrl[1] : 0.0),
        (model->nu > 2 ? data->ctrl[2] : 0.0),
        (model->nu > 5 ? data->ctrl[5] : 0.0),
        (model->nu > 11 ? data->ctrl[11] : 0.0));
    std::fflush(stdout);
  }

  CheckSensorDim(model, counter);
}

}  // namespace mjpc