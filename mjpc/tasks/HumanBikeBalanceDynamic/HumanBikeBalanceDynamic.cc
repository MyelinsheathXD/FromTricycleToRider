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

#include "mjpc/tasks/HumanBikeBalanceDynamic/HumanBikeBalanceDynamic.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

// ---------- Random target spawning settings ----------
constexpr double kTargetMinRadius = 3.0;               // [m] min distance from bike
constexpr double kTargetMaxRadius = 8.0;               // [m] max distance from bike
constexpr double kTargetMaxAngle = 60.0 * kDegToRad;   // cone half-angle ahead of bike
constexpr double kTargetReachDist = 0.8;               // [m] "reached" -> respawn
constexpr double kTargetMaxHold = 15.0;                // [s] respawn if not reached
constexpr double kArenaLimit = 40.0;                   // [m] clamp |x|,|y|

// All 23 humanoid hinge joints in exact qpos order
constexpr std::array<const char*, 23> kHumanJointNames = {
    "abdomen_z",       "abdomen_y",       "abdomen_x",
    "hip_x_right",     "hip_z_right",     "hip_y_right",
    "knee_right",      "ankle_y_right",   "ankle_x_right",
    "hip_x_left",      "hip_z_left",      "hip_y_left",
    "knee_left",       "ankle_y_left",    "ankle_x_left",
    "shoulder1_right", "shoulder2_right", "shoulder3_right", "elbow_right",
    "shoulder1_left",  "shoulder2_left",  "shoulder3_left",  "elbow_left"};

// Initial cycling posture matching the "home" keyframe in XML
constexpr std::array<double, 23> kHumanInitialQpos = {
    0.0,    0.0,    0.0,
    -0.050, -0.280, -1.179, -1.732, -0.628, 0.0,
    -0.050, -0.280, -1.179, -1.732, -0.628, 0.0,
    0.490,  0.041,  0.0,    -1.516,
    0.490,  0.041,  0.0,    -1.516};

// Firmer abdomen to keep torso steady & prevent side-to-side wobble
constexpr std::array<double, 23> kHumanJointPosWeights = {
    1.50, 2.20, 1.40,  // abdomen z, y, x
    1.50, 1.20, 0.50, 1.20, 0.80, 0.80,  // right leg
    1.50, 1.20, 0.50, 1.20, 0.80, 0.80,  // left leg
    0.15, 0.15, 0.15, 0.15,              // right arm (muscle steering)
    0.15, 0.15, 0.15, 0.15               // left arm (muscle steering)
};

double WrapAngleRad(double angle) {
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

void GetChassisHeading(const mjModel* model, const mjData* data,
                       double& hx, double& hy) {
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (bike_id >= 0) {
    const double* xmat = data->xmat + 9 * bike_id;
    double fx = xmat[0];
    double fy = xmat[3];
    double norm = std::sqrt(fx * fx + fy * fy);
    hx = (norm > 1e-6) ? (fx / norm) : 1.0;
    hy = (norm > 1e-6) ? (fy / norm) : 0.0;
    return;
  }
  hx = 1.0;
  hy = 0.0;
}

void UpdateTargetMocapVisual(const mjModel* model, mjData* data,
                             double tx, double ty) {
  int body_id = mj_name2id(model, mjOBJ_BODY, "target_pos_vis");
  if (body_id < 0) return;
  int mocap_id = model->body_mocapid[body_id];
  if (mocap_id < 0) return;
  data->mocap_pos[3 * mocap_id + 0] = tx;
  data->mocap_pos[3 * mocap_id + 1] = ty;
  data->mocap_pos[3 * mocap_id + 2] = 0.30;
}

}  // namespace

std::string HumanBikeBalanceDynamic::XmlPath() const {
  return GetModelPath("HumanBikeBalanceDynamic/task.xml");
}

std::string HumanBikeBalanceDynamic::Name() const {
  return "HumanBikeBalanceDynamic";
}

void HumanBikeBalanceDynamic::TransitionLocked(mjModel* model, mjData* data) {
  double slider_x = (parameters.size() > 1) ? parameters[1] : 8.0;
  double slider_y = (parameters.size() > 2) ? parameters[2] : 0.0;

  int target_body = mj_name2id(model, mjOBJ_BODY, "target_pos_vis");
  int bike_body = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (target_body < 0 || bike_body < 0) return;
  int mocap_id = model->body_mocapid[target_body];
  if (mocap_id < 0) return;

  double* tp = data->mocap_pos + 3 * mocap_id;
  const double* bike_pos = data->xpos + 3 * bike_body;

  // Simulation was reset -> restart timer
  if (data->time < last_time_) {
    next_change_time_ = data->time + kTargetMaxHold;
    last_target_x_ = slider_x;
    last_target_y_ = slider_y;
  }
  last_time_ = data->time;

  // Manual override: user moved the slider
  if (std::abs(slider_x - last_target_x_) > 1e-5 ||
      std::abs(slider_y - last_target_y_) > 1e-5) {
    UpdateTargetMocapVisual(model, data, slider_x, slider_y);
    last_target_x_ = slider_x;
    last_target_y_ = slider_y;
    next_change_time_ = data->time + kTargetMaxHold;
    return;
  }

  // Respawn when reached or timed out
  double dist = std::hypot(tp[0] - bike_pos[0], tp[1] - bike_pos[1]);
  bool reached = dist < kTargetReachDist;
  bool timeout = data->time > next_change_time_;
  if (!reached && !timeout) return;

  double hx, hy;
  GetChassisHeading(model, data, hx, hy);
  double heading = std::atan2(hy, hx);

  std::uniform_real_distribution<double> ang(-kTargetMaxAngle, kTargetMaxAngle);
  std::uniform_real_distribution<double> rad(kTargetMinRadius, kTargetMaxRadius);

  double a = heading + ang(rng_);
  double r = rad(rng_);
  double nx = std::clamp(bike_pos[0] + r * std::cos(a), -kArenaLimit, kArenaLimit);
  double ny = std::clamp(bike_pos[1] + r * std::sin(a), -kArenaLimit, kArenaLimit);

  UpdateTargetMocapVisual(model, data, nx, ny);
  next_change_time_ = data->time + kTargetMaxHold;
}

void HumanBikeBalanceDynamic::ResidualFn::Residual(const mjModel* model,
                                                     const mjData* data,
                                                     double* residual) const {
  double target_speed = (parameters_.size() > 0) ? parameters_[0] : 3.5;
  double max_lean_deg = (parameters_.size() > 3) ? parameters_[3] : 18.0;

  int counter = 0;

  // Always reads live mocap position (supports both slider moves and viewer dragging)
  double* target_pos = SensorByName(model, data, "target_pos");
  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_up = SensorByName(model, data, "chassis_up");
  double* chassis_vel = SensorByName(model, data, "chassis_vel");
  double* chassis_angvel = SensorByName(model, data, "chassis_angvel");

  double* bike_com = SensorByName(model, data, "bike_com");
  double* bike_com_vel = SensorByName(model, data, "bike_com_vel");
  double* human_com = SensorByName(model, data, "human_com");
  double* human_com_vel = SensorByName(model, data, "human_com_vel");
  double* torso_up = SensorByName(model, data, "torso_up");

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  int human_id = mj_name2id(model, mjOBJ_BODY, "torso");
  double m_bike = (bike_id >= 0) ? model->body_subtreemass[bike_id] : 1.0;
  double m_human = (human_id >= 0) ? model->body_subtreemass[human_id] : 1.0;
  double m_total = std::max(1e-6, m_bike + m_human);

  double total_com[3], total_com_vel[3];
  for (int i = 0; i < 3; ++i) {
    total_com[i] = (m_bike * bike_com[i] + m_human * human_com[i]) / m_total;
    total_com_vel[i] =
        (m_bike * bike_com_vel[i] + m_human * human_com_vel[i]) / m_total;
  }

  double steer_angle = *SensorByName(model, data, "steer_angle");
  double steer_vel = *SensorByName(model, data, "steer_vel");
  double* front_trunk_y = SensorByName(model, data, "front_trunk_y");

  // Forward unit vector (hx, hy) and left-lateral unit vector (lx, ly)
  double hx = 1.0, hy = 0.0;
  GetChassisHeading(model, data, hx, hy);
  double lx = -hy;
  double ly = hx;

  // Target geometry & smooth, conservative desired lean angle
  double dx = target_pos[0] - chassis_pos[0];
  double dy = target_pos[1] - chassis_pos[1];
  double dist = std::sqrt(dx * dx + dy * dy);
  double current_yaw = std::atan2(hy, hx);
  double target_yaw = (dist > 0.3) ? std::atan2(dy, dx) : current_yaw;
  double heading_err = WrapAngleRad(target_yaw - current_yaw);

  // Fade steering/lean gently near target to avoid wobble
  double nav_scale = std::clamp((dist - 0.3) / 2.5, 0.0, 1.0);
  double max_lean_rad = std::clamp(max_lean_deg, 5.0, 35.0) * kDegToRad;
  double desired_lean_rad =
      std::clamp(0.45 * nav_scale * heading_err, -max_lean_rad, max_lean_rad);

  // ---------- Residuals 0..2: Balance (dim=3: roll, CoM pendulum, pitch) ----------
  double roll_lat = chassis_up[0] * lx + chassis_up[1] * ly;
  double frame_roll_angle = std::atan2(roll_lat, std::max(0.1, chassis_up[2]));
  double left_roll_rate = -(chassis_angvel[0] * hx + chassis_angvel[1] * hy);

  // Pitch angle (positive = nose up / wheelie) and pitch rate
  double pitch_fwd = chassis_up[0] * hx + chassis_up[1] * hy;
  double frame_pitch_angle = std::atan2(-pitch_fwd, std::max(0.1, chassis_up[2]));
  double pitch_rate = chassis_angvel[0] * lx + chassis_angvel[1] * ly;

  double com_lat_offset = (total_com[0] - chassis_pos[0]) * lx +
                          (total_com[1] - chassis_pos[1]) * ly;
  double com_height = std::max(0.15, total_com[2]);
  double pend_angle = std::atan2(com_lat_offset, com_height);

  double v_com_lat = (total_com_vel[0] - chassis_vel[0]) * lx +
                     (total_com_vel[1] - chassis_vel[1]) * ly;
  double v_com_z = total_com_vel[2];
  double r_sq = com_lat_offset * com_lat_offset + com_height * com_height;
  double pend_rate = (v_com_lat * com_height - com_lat_offset * v_com_z) / r_sq;

  // Couple handlebar steer angle into roll recovery & desired turn lean
  double steer_target_rad = 1.6 * (frame_roll_angle - desired_lean_rad);
  double steer_align_err = steer_angle - steer_target_rad;
  double trunk_roll_err = front_trunk_y[2];

  residual[counter++] = 2.20 * (frame_roll_angle - desired_lean_rad) +
                        0.70 * left_roll_rate + 0.15 * trunk_roll_err;
  residual[counter++] = 2.40 * (pend_angle - desired_lean_rad) +
                        0.75 * pend_rate - 0.12 * steer_align_err +
                        0.06 * steer_vel;
  // Keeps BOTH wheels planted on the floor (stops wheelies)
  residual[counter++] = 2.80 * frame_pitch_angle + 0.80 * pitch_rate;

  // ---------- Residual 3: ForwardSpeed (dim=1) ----------
  double v_forward = chassis_vel[0] * hx + chassis_vel[1] * hy;
  double launch_ramp = std::clamp(data->time / 1.0, 0.25, 1.0);
  double dist_scale = (dist > 1.0) ? 1.0 : std::clamp(dist, 0.0, 1.0);
  double desired_speed = target_speed * launch_ramp * dist_scale;
  residual[counter++] = v_forward - desired_speed;

  // ---------- Residuals 4..5: TargetTrack (dim=2) ----------
  double yaw_rate = chassis_angvel[2];
  residual[counter++] = nav_scale * heading_err - 0.20 * yaw_rate;
  residual[counter++] = 0.12 * dist;

  // ---------- Residuals 6..7: CoMTrim (dim=2) ----------
  double human_lat_offset = (human_com[0] - chassis_pos[0]) * lx +
                            (human_com[1] - chassis_pos[1]) * ly;
  double human_lat_vel = (human_com_vel[0] - chassis_vel[0]) * lx +
                         (human_com_vel[1] - chassis_vel[1]) * ly;
  double desired_human_lat = 0.22 * std::sin(desired_lean_rad);
  residual[counter++] =
      0.45 * (human_lat_offset - desired_human_lat) + 0.22 * human_lat_vel;
  residual[counter++] = 0.70 * (0.85 - torso_up[2]);

  // ---------- Residuals 8..31: ControlEffort (dim=24) ----------
  for (int i = 0; i < 23; ++i) {
    residual[counter++] = 0.12 * ((model->nu > i) ? data->ctrl[i] : 0.0);
  }
  residual[counter++] = 0.20 * ((model->nu > 23) ? data->ctrl[23] : 0.0);

  // ---------- Residuals 32..54: Posture (dim=23) ----------
  for (size_t i = 0; i < kHumanJointNames.size(); ++i) {
    int jnt_id = mj_name2id(model, mjOBJ_JOINT, kHumanJointNames[i]);
    double r_jnt = 0.0;
    if (jnt_id >= 0) {
      int qpos_adr = model->jnt_qposadr[jnt_id];
      double q_err = data->qpos[qpos_adr] - kHumanInitialQpos[i];
      r_jnt = kHumanJointPosWeights[i] * q_err;
    }
    residual[counter++] = r_jnt;
  }

  CheckSensorDim(model, counter);
}

}  // namespace mjpc