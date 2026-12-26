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

#include "mjpc/tasks/HumanBikeBalanceStatic/HumanBikeBalanceStatic.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

// Default upper-body target position in bicycle local coordinates (m)
constexpr double kDefaultUpperBikeX = -0.150;
constexpr double kDefaultUpperBikeY = 0.000;
constexpr double kDefaultUpperBikeZ = 1.345;

// Saddle/pelvis lean pivot in bicycle local coordinates (matches saddle_attach_frame)
constexpr double kLeanPivotBike[3] = {-0.180, 0.000, 0.800};

// All 21 humanoid hinge joints in exact qpos order
constexpr std::array<const char*, 21> kHumanJointNames = {
    "abdomen_z",       "abdomen_y",       "abdomen_x",
    "hip_x_right",     "hip_z_right",     "hip_y_right",
    "knee_right",      "ankle_y_right",   "ankle_x_right",
    "hip_x_left",      "hip_z_left",      "hip_y_left",
    "knee_left",       "ankle_y_left",    "ankle_x_left",
    "shoulder1_right", "shoulder2_right", "elbow_right",
    "shoulder1_left",  "shoulder2_left",  "elbow_left"};

// Initial humanoid joint angles (rad) matching the "home" keyframe in XML
constexpr std::array<double, 21> kHumanInitialQpos = {
    0.0,    0.0,    0.0,
    -0.050, -0.280, -1.179, -1.732, -0.628, 0.0,
    -0.050, -0.280, -1.179, -1.732, -0.628, 0.0,
    0.490,  0.041,  -1.516,
    0.490,  0.041,  -1.516};

// Per-joint position stiffness weights:
// - Compliant on abdomen (z/y/x) & arms so torso position + chest quaternion
//   control upper body directly and arms reach full +-40 deg steer at +-40 deg lean
// - High on legs (hips, knees, ankles) so lower body stays planted
constexpr std::array<double, 21> kHumanJointPosWeights = {
    0.08,  // abdomen_z
    0.08,  // abdomen_y
    0.08,  // abdomen_x
    3.50,  // hip_x_right
    3.00,  // hip_z_right
    3.00,  // hip_y_right
    3.00,  // knee_right
    2.00,  // ankle_y_right
    2.00,  // ankle_x_right
    3.50,  // hip_x_left
    3.00,  // hip_z_left
    3.00,  // hip_y_left
    3.00,  // knee_left
    2.00,  // ankle_y_left
    2.00,  // ankle_x_left
    0.03,  // shoulder1_right (ultra-compliant for deep elbow flexion & reach)
    0.03,  // shoulder2_right
    0.03,  // elbow_right
    0.03,  // shoulder1_left
    0.03,  // shoulder2_left
    0.03   // elbow_left
};

constexpr std::array<double, 21> kHumanJointVelWeights = {
    0.08, 0.08, 0.10,
    0.25, 0.20, 0.20, 0.20, 0.15, 0.15,
    0.25, 0.20, 0.20, 0.20, 0.15, 0.15,
    0.03, 0.03, 0.03,
    0.03, 0.03, 0.03};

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

// Build unit quaternion from desired forward (+X) & up (+Z) direction vectors
// in bicycle local frame (optional helper if specifying direction vectors directly)
void DirVectorsToQuat(const double forward_dir[3], const double up_hint[3],
                      double quat[4]) {
  double x_ax[3] = {forward_dir[0], forward_dir[1], forward_dir[2]};
  if (mju_normalize3(x_ax) < 1e-8) {
    x_ax[0] = 1.0;
    x_ax[1] = 0.0;
    x_ax[2] = 0.0;
  }
  double y_ax[3];
  mju_cross(y_ax, up_hint, x_ax);
  if (mju_normalize3(y_ax) < 1e-8) {
    y_ax[0] = 0.0;
    y_ax[1] = 1.0;
    y_ax[2] = 0.0;
  }
  double z_ax[3];
  mju_cross(z_ax, x_ax, y_ax);
  mju_normalize3(z_ax);

  double R_local[9] = {
      x_ax[0], y_ax[0], z_ax[0],
      x_ax[1], y_ax[1], z_ax[1],
      x_ax[2], y_ax[2], z_ax[2]};
  mju_mat2Quat(quat, R_local);
}

// Computes desired upper-body position & orientation in bicycle local frame:
// 1. Rotates base_upper_bike around kLeanPivotBike by human_lean_deg (about bike +X)
//    and adds a small ergonomic forward reach assist at large lean angles
// 2. Composes q_lean(human_lean_deg) * q_child(chest_rpy_deg) so child orientation
//    inherits the rider lean frame locally
void ComputeLeanedUpperTarget(double human_lean_deg,
                              const double base_upper_bike[3],
                              const double chest_rpy_deg[3],
                              double target_upper_bike_out[3],
                              double q_des_local_out[4]) {
  double lean_rad = std::clamp(human_lean_deg, -40.0, 40.0) * kDegToRad;
  double c = std::cos(lean_rad);
  double s = std::sin(lean_rad);

  // Relative vector from saddle pivot to base chest position
  double rx = base_upper_bike[0] - kLeanPivotBike[0];
  double ry = base_upper_bike[1] - kLeanPivotBike[1];
  double rz = base_upper_bike[2] - kLeanPivotBike[2];

  // Slight forward ergonomic shift at large lean angles (+0.08m * sin^2(lean))
  // so the outside arm reaches full +-40 deg handlebar rotation comfortably
  double forward_reach_assist = 0.08 * (s * s);

  // Rotate around bike forward (+X) axis: +lean_rad leans rider to bike's left (+Y)
  target_upper_bike_out[0] = kLeanPivotBike[0] + rx + forward_reach_assist;
  target_upper_bike_out[1] = kLeanPivotBike[1] + (c * ry - s * rz);
  target_upper_bike_out[2] = kLeanPivotBike[2] + (s * ry + c * rz);

  // Parent lean quaternion around bike +X
  double q_lean[4] = {std::cos(0.5 * lean_rad), std::sin(0.5 * lean_rad), 0.0,
                      0.0};

  // Child local chest orientation offset
  double q_child[4];
  EulerToQuatZYX(chest_rpy_deg[0] * kDegToRad, chest_rpy_deg[1] * kDegToRad,
                 chest_rpy_deg[2] * kDegToRad, q_child);

  // Compose: q_des_local = q_lean * q_child
  mju_mulQuat(q_des_local_out, q_lean, q_child);
  mju_normalize4(q_des_local_out);
}

// Updates the visual-only mocap target frame ("chest_target_vis") in world space
void UpdateTargetMocapVisual(const mjModel* model, mjData* data,
                             const double target_local_pos[3],
                             const double q_des_local[4]) {
  int mocap_body_id = mj_name2id(model, mjOBJ_BODY, "chest_target_vis");
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (mocap_body_id < 0 || bike_id < 0) return;

  int mocap_id = model->body_mocapid[mocap_body_id];
  if (mocap_id < 0) return;

  double target_world[3];
  BikeLocalToWorld(model, data, target_local_pos, target_world);
  mju_copy3(data->mocap_pos + 3 * mocap_id, target_world);

  int target_site_id = mj_name2id(model, mjOBJ_SITE, "torso_target_site");
  if (target_site_id >= 0) {
    mju_copy3(data->site_xpos + 3 * target_site_id, target_world);
  }

  double q_bike[4];
  mju_mat2Quat(q_bike, data->xmat + 9 * bike_id);
  double q_des_world[4];
  mju_mulQuat(q_des_world, q_bike, q_des_local);
  mju_normalize4(q_des_world);
  mju_copy4(data->mocap_quat + 4 * mocap_id, q_des_world);
}

struct DebugSnapshot {
  double sim_time;
  double target_steer_deg;
  double target_rod_deg;
  double target_lean_deg;
  double steer_angle_deg;
  double steer_vel_deg_s;
  double target_upper_bike[3];
  double actual_upper_bike[3];
  double target_chest_rpy_deg[3];
  double chest_rot_err_deg[3];
  double leg_max_err_deg;
  double knee_lat_sym_mm;
  double res_steer;
  double res_upper_pos_rms;
  double res_upper_rot_rms;
  double res_plane_rms;
  double res_pose_rms;
};

void MaybeLogDebugState(const mjModel* model, const mjData* data,
                        const DebugSnapshot& s) {
  static std::mutex log_mutex;
  static double last_main_sim_time = -1.0;
  static double last_logged_sim_time = -1.0;
  static int log_count = 0;

  std::lock_guard<std::mutex> lock(log_mutex);

  bool is_reset = (s.sim_time < 0.05 && last_main_sim_time > 0.2);
  bool is_forward_step =
      (s.sim_time >= last_main_sim_time) &&
      ((s.sim_time - last_main_sim_time) < 0.1 || last_main_sim_time < 0.0);

  if (!is_reset && !is_forward_step) {
    return;
  }
  last_main_sim_time = s.sim_time;

  if (is_reset) {
    last_logged_sim_time = -1.0;
  }

  if (last_logged_sim_time >= 0.0 &&
      (s.sim_time - last_logged_sim_time) < 1.0) {
    return;
  }
  last_logged_sim_time = s.sim_time;
  ++log_count;

  auto jnt_deg = [&](const char* name) -> double {
    int j = mj_name2id(model, mjOBJ_JOINT, name);
    if (j < 0) return 0.0;
    return data->qpos[model->jnt_qposadr[j]] * kRadToDeg;
  };

  double err_x_mm = (s.actual_upper_bike[0] - s.target_upper_bike[0]) * 1000.0;
  double err_y_mm = (s.actual_upper_bike[1] - s.target_upper_bike[1]) * 1000.0;
  double err_z_mm = (s.actual_upper_bike[2] - s.target_upper_bike[2]) * 1000.0;

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "\n==================== [HumanBikeBalanceStatic Debug #" << log_count
      << " | sim_t=" << s.sim_time << "s] ====================\n";
  oss << "STEER & LEAN   : target_steer=" << s.target_steer_deg
      << " deg (actual=" << s.steer_angle_deg << " deg)"
      << " | rod_roll=" << jnt_deg("bike_roll_joint") << " deg"
      << " | human_lean=" << s.target_lean_deg << " deg\n";
  oss << "UPPER POS (m)  : target=(" << s.target_upper_bike[0] << ", "
      << s.target_upper_bike[1] << ", " << s.target_upper_bike[2] << ")"
      << " | actual=(" << s.actual_upper_bike[0] << ", "
      << s.actual_upper_bike[1] << ", " << s.actual_upper_bike[2] << ")\n";
  oss << "UPPER POS ERR  : dx=" << err_x_mm << " mm | dy=" << err_y_mm
      << " mm | dz=" << err_z_mm << " mm\n";
  oss << "CHEST ROT ERR  : child_rpy=(" << s.target_chest_rpy_deg[0] << ", "
      << s.target_chest_rpy_deg[1] << ", " << s.target_chest_rpy_deg[2]
      << ") deg | err_rpy=(" << s.chest_rot_err_deg[0] << ", "
      << s.chest_rot_err_deg[1] << ", " << s.chest_rot_err_deg[2] << ") deg\n";
  oss << "JOINTS (ARM/C) : abd(x/y/z)=" << jnt_deg("abdomen_x") << "/"
      << jnt_deg("abdomen_y") << "/" << jnt_deg("abdomen_z")
      << " | elbow(R/L)=" << jnt_deg("elbow_right") << "/"
      << jnt_deg("elbow_left") << " deg\n";
  oss << "RESIDUALS      : steer=" << s.res_steer
      << " | pos_rms=" << s.res_upper_pos_rms
      << " | rot_rms=" << s.res_upper_rot_rms
      << " | plane_rms=" << s.res_plane_rms
      << " | pose_rms=" << s.res_pose_rms << "\n";
  oss << "====================================================================================\n";

  std::string msg = oss.str();
  std::cout << msg << std::flush;

  std::ofstream outfile("human_bike_debug.log", std::ios::app);
  if (outfile.is_open()) {
    outfile << msg;
  }
}

}  // namespace

std::string HumanBikeBalanceStatic::XmlPath() const {
  return GetModelPath("HumanBikeBalanceStatic/task.xml");
}

std::string HumanBikeBalanceStatic::Name() const {
  return "HumanBikeBalanceStatic";
}

void HumanBikeBalanceStatic::TransitionLocked(mjModel* model, mjData* data) {
  if (parameters.size() > 1) {
    ApplyUserRodRollPose(model, data, parameters[1], /*refresh_kinematics=*/false);
  }
  double human_lean_deg = (parameters.size() > 2) ? parameters[2] : 0.0;
  double base_upper_bike[3] = {
      (parameters.size() > 3) ? parameters[3] : kDefaultUpperBikeX,
      (parameters.size() > 4) ? parameters[4] : kDefaultUpperBikeY,
      (parameters.size() > 5) ? parameters[5] : kDefaultUpperBikeZ};
  double chest_rpy_deg[3] = {
      (parameters.size() > 6) ? parameters[6] : 0.0,
      (parameters.size() > 7) ? parameters[7] : 0.0,
      (parameters.size() > 8) ? parameters[8] : 0.0};

  double target_upper_bike[3];
  double q_des_local[4];
  ComputeLeanedUpperTarget(human_lean_deg, base_upper_bike, chest_rpy_deg,
                           target_upper_bike, q_des_local);
  UpdateTargetMocapVisual(model, data, target_upper_bike, q_des_local);
}

void HumanBikeBalanceStatic::ResidualFn::Residual(const mjModel* model,
                                                  const mjData* data,
                                                  double* residual) const {
  double target_steer_deg = (parameters_.size() > 0) ? parameters_[0] : 0.0;
  double target_rod_deg = (parameters_.size() > 1) ? parameters_[1] : 0.0;
  double human_lean_deg = (parameters_.size() > 2) ? parameters_[2] : 0.0;
  double base_upper_bike[3] = {
      (parameters_.size() > 3) ? parameters_[3] : kDefaultUpperBikeX,
      (parameters_.size() > 4) ? parameters_[4] : kDefaultUpperBikeY,
      (parameters_.size() > 5) ? parameters_[5] : kDefaultUpperBikeZ};
  double target_chest_rpy_deg[3] = {
      (parameters_.size() > 6) ? parameters_[6] : 0.0,
      (parameters_.size() > 7) ? parameters_[7] : 0.0,
      (parameters_.size() > 8) ? parameters_[8] : 0.0};

  // Enforce user-controlled ground roll rod angle directly via joint qpos
  ApplyUserRodRollPose(model, const_cast<mjData*>(data), target_rod_deg,
                       /*refresh_kinematics=*/true);

  // Compute leaned upper-body target position & child chest quaternion in bike frame
  double target_upper_bike[3];
  double q_des_local[4];
  ComputeLeanedUpperTarget(human_lean_deg, base_upper_bike,
                           target_chest_rpy_deg, target_upper_bike,
                           q_des_local);

  UpdateTargetMocapVisual(model, const_cast<mjData*>(data), target_upper_bike,
                          q_des_local);

  int counter = 0;

  // 1. Front wheel steering angle tracking (high authority so arms drive full +-40 deg even at +-40 deg lean)
  double target_steer_rad =
      std::clamp(target_steer_deg * kDegToRad, -1.2217, 1.2217);  // +-70 deg
  double actual_steer_rad = *SensorByName(model, data, "steer_angle");
  double actual_steer_vel = *SensorByName(model, data, "steer_vel");

  double steer_err = actual_steer_rad - target_steer_rad;
  double r_steer = 18.00 * steer_err + 0.50 * actual_steer_vel;
  residual[counter++] = r_steer;

  // 2. Upper-body position tracking in bicycle local transform (3 residuals: X, Y, Z)
  double* torso_track_world = SensorByName(model, data, "torso_track_pos");
  double* torso_track_vel = SensorByName(model, data, "torso_track_vel");
  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_x = SensorByName(model, data, "chassis_x");
  double* chassis_y = SensorByName(model, data, "chassis_y");
  double* chassis_up = SensorByName(model, data, "chassis_up");

  double actual_upper_bike[3];
  WorldToBikeLocal(model, data, torso_track_world, actual_upper_bike);

  double vel_bike[3] = {
      torso_track_vel[0] * chassis_x[0] + torso_track_vel[1] * chassis_x[1] +
          torso_track_vel[2] * chassis_x[2],
      torso_track_vel[0] * chassis_y[0] + torso_track_vel[1] * chassis_y[1] +
          torso_track_vel[2] * chassis_y[2],
      torso_track_vel[0] * chassis_up[0] + torso_track_vel[1] * chassis_up[1] +
          torso_track_vel[2] * chassis_up[2]};

  constexpr double kUpperPosGain[3] = {18.0, 22.0, 18.0};
  constexpr double kUpperVelGain[3] = {1.2, 1.5, 1.2};

  double r_upper[3];
  for (int axis = 0; axis < 3; ++axis) {
    double pos_err = actual_upper_bike[axis] - target_upper_bike[axis];
    r_upper[axis] =
        kUpperPosGain[axis] * pos_err + kUpperVelGain[axis] * vel_bike[axis];
    residual[counter++] = r_upper[axis];
  }

  // 3. Chest / Torso Orientation Tracking in Bicycle Local Transform (Quaternion SO(3) error)
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  int torso_id = mj_name2id(model, mjOBJ_BODY, "torso");

  double rot_err_rad[3] = {0.0, 0.0, 0.0};
  if (bike_id >= 0 && torso_id >= 0) {
    // R_torso_in_bike = R_bike^T * R_torso
    double R_torso_bike[9];
    mju_mulMatTMat(R_torso_bike, data->xmat + 9 * bike_id,
                   data->xmat + 9 * torso_id, 3, 3, 3);
    double q_act_local[4];
    mju_mat2Quat(q_act_local, R_torso_bike);

    // Ensure shortest geodesic quaternion hemisphere
    if (mju_dot(q_des_local, q_act_local, 4) < 0.0) {
      for (int k = 0; k < 4; ++k) q_act_local[k] = -q_act_local[k];
    }

    // q_err = q_des^{-1} * q_act -> 3D rotation vector error in bike/chest local frame
    double q_des_conj[4] = {q_des_local[0], -q_des_local[1], -q_des_local[2],
                            -q_des_local[3]};
    double q_err[4];
    mju_mulQuat(q_err, q_des_conj, q_act_local);
    rot_err_rad[0] = 2.0 * q_err[1];
    rot_err_rad[1] = 2.0 * q_err[2];
    rot_err_rad[2] = 2.0 * q_err[3];
  }

  double* torso_angvel_world = SensorByName(model, data, "torso_angvel");
  double angvel_bike[3] = {
      torso_angvel_world[0] * chassis_x[0] +
          torso_angvel_world[1] * chassis_x[1] +
          torso_angvel_world[2] * chassis_x[2],
      torso_angvel_world[0] * chassis_y[0] +
          torso_angvel_world[1] * chassis_y[1] +
          torso_angvel_world[2] * chassis_y[2],
      torso_angvel_world[0] * chassis_up[0] +
          torso_angvel_world[1] * chassis_up[1] +
          torso_angvel_world[2] * chassis_up[2]};

  // Stiff on roll & pitch (keep chest aligned with lean angle), slightly compliant on yaw
  // so shoulders can reach full +-40 deg steering at +-40 deg body lean
  constexpr double kChestRotGain[3] = {6.5, 6.5, 1.5};
  constexpr double kChestAngVelGain[3] = {0.35, 0.35, 0.15};

  double r_rot[3];
  for (int axis = 0; axis < 3; ++axis) {
    r_rot[axis] = kChestRotGain[axis] * rot_err_rad[axis] +
                  kChestAngVelGain[axis] * angvel_bike[axis];
    residual[counter++] = r_rot[axis];
  }

  // 4. Keep pelvis & legs coplanar/symmetric with the bicycle frame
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

  double r_plane0 = 0.0;  // Lateral torso position controlled by HumanLeanDeg + UpperBikeY
  double r_plane1 = 12.0 * pelvis_lat;
  double r_plane2 = 10.0 * thigh_lat_sum;
  double r_plane3 = 10.0 * shin_lat_sum;
  double r_plane4 = 0.0;  // Chest 3D orientation controlled by r_rot[0..2]

  residual[counter++] = r_plane0;
  residual[counter++] = r_plane1;
  residual[counter++] = r_plane2;
  residual[counter++] = r_plane3;
  residual[counter++] = r_plane4;

  // 5. Joint posture residuals (strict on legs, compliant on spine/arms)
  double max_leg_err_rad = 0.0;
  double sum_sq_pose_res = 0.0;
  for (size_t i = 0; i < kHumanJointNames.size(); ++i) {
    int jnt_id = mj_name2id(model, mjOBJ_JOINT, kHumanJointNames[i]);
    double r_jnt = 0.0;
    if (jnt_id >= 0) {
      int qpos_adr = model->jnt_qposadr[jnt_id];
      int dof_adr = model->jnt_dofadr[jnt_id];
      double q_err = data->qpos[qpos_adr] - kHumanInitialQpos[i];
      double q_vel = data->qvel[dof_adr];
      if (i >= 3 && i < 15) {
        max_leg_err_rad = std::max(max_leg_err_rad, std::abs(q_err));
      }
      r_jnt = kHumanJointPosWeights[i] * q_err +
              kHumanJointVelWeights[i] * q_vel;
    }
    sum_sq_pose_res += r_jnt * r_jnt;
    residual[counter++] = r_jnt;
  }

  // 6. Light actuator effort damping for smooth steering & posture hold
  for (int i = 0; i < 22; ++i) {
    double u = (model->nu > i) ? data->ctrl[i] : 0.0;
    residual[counter++] = 0.05 * u;
  }

  CheckSensorDim(model, counter);

  // Periodic 1.0-second debug log
  double upper_pos_rms = std::sqrt((r_upper[0] * r_upper[0] +
                                    r_upper[1] * r_upper[1] +
                                    r_upper[2] * r_upper[2]) /
                                   3.0);
  double upper_rot_rms = std::sqrt(
      (r_rot[0] * r_rot[0] + r_rot[1] * r_rot[1] + r_rot[2] * r_rot[2]) / 3.0);
  double plane_rms = std::sqrt((r_plane0 * r_plane0 + r_plane1 * r_plane1 +
                                r_plane2 * r_plane2 + r_plane3 * r_plane3 +
                                r_plane4 * r_plane4) /
                               5.0);
  DebugSnapshot snap{};
  snap.sim_time = data->time;
  snap.target_steer_deg = target_steer_deg;
  snap.target_rod_deg = target_rod_deg;
  snap.target_lean_deg = human_lean_deg;
  snap.steer_angle_deg = actual_steer_rad * kRadToDeg;
  snap.steer_vel_deg_s = actual_steer_vel * kRadToDeg;
  for (int k = 0; k < 3; ++k) {
    snap.target_upper_bike[k] = target_upper_bike[k];
    snap.actual_upper_bike[k] = actual_upper_bike[k];
    snap.target_chest_rpy_deg[k] = target_chest_rpy_deg[k];
    snap.chest_rot_err_deg[k] = rot_err_rad[k] * kRadToDeg;
  }
  snap.leg_max_err_deg = max_leg_err_rad * kRadToDeg;
  snap.knee_lat_sym_mm = shin_lat_sum * 1000.0;
  snap.res_steer = r_steer;
  snap.res_upper_pos_rms = upper_pos_rms;
  snap.res_upper_rot_rms = upper_rot_rms;
  snap.res_plane_rms = plane_rms;
  snap.res_pose_rms = std::sqrt(sum_sq_pose_res / kHumanJointNames.size());

  MaybeLogDebugState(model, data, snap);
}

}  // namespace mjpc