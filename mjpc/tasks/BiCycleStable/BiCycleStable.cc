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

#include "mjpc/tasks/BiCycleStable/BiCycleStable.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {
constexpr double kGravity = 9.81;
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
constexpr int kMaxSplineMarkers = 12;

double WrapAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

void GetChassisHeading(const mjData* data, double& hx, double& hy, double& yaw) {
  double qw = data->qpos[3];
  double qx = data->qpos[4];
  double qy = data->qpos[5];
  double qz = data->qpos[6];

  double fx = 1.0 - 2.0 * (qy * qy + qz * qz);
  double fy = 2.0 * (qx * qy + qw * qz);
  double norm = std::sqrt(fx * fx + fy * fy);
  hx = (norm > 1e-6) ? (fx / norm) : 1.0;
  hy = (norm > 1e-6) ? (fy / norm) : 0.0;
  yaw = std::atan2(hy, hx);
}

void EvalSplineAtS(double x0, double y0, double yaw0, double kappa,
                   double s, double& px, double& py, double& pyaw) {
  double dtheta = kappa * s;
  double local_x = 0.0;
  double local_y = 0.0;

  if (std::abs(dtheta) < 1e-4) {
    local_x = s * (1.0 - (dtheta * dtheta) / 6.0);
    local_y = s * (0.5 * dtheta - (dtheta * dtheta * dtheta) / 24.0);
  } else {
    local_x = std::sin(dtheta) / kappa;
    local_y = (1.0 - std::cos(dtheta)) / kappa;
  }

  double c0 = std::cos(yaw0);
  double s0 = std::sin(yaw0);
  px = x0 + c0 * local_x - s0 * local_y;
  py = y0 + s0 * local_x + c0 * local_y;
  pyaw = WrapAngle(yaw0 + dtheta);
}
}  // namespace

std::string BiCycleStable::XmlPath() const {
  return GetModelPath("BiCycleStable/task.xml");
}

std::string BiCycleStable::XmlPath2() const {
  return GetModelPath("BiCycleStable/task.xml");
}

std::string BiCycleStable::Name() const {
  return "BiCycleStable";
}

void BiCycleStable::ResidualFn::Residual(const mjModel* model,
                                         const mjData* data,
                                         double* residual) const {
  int counter = 0;

  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_up = SensorByName(model, data, "chassis_up");
  double* chassis_vel = SensorByName(model, data, "chassis_vel");
  double* chassis_angvel = SensorByName(model, data, "chassis_angvel");
  double* total_com = SensorByName(model, data, "total_com");
  double* total_com_vel = SensorByName(model, data, "total_com_vel");
  double steer_vel = *SensorByName(model, data, "steer_vel");
  double com_shift_pos = *SensorByName(model, data, "com_shift_pos");
  double com_shift_vel = *SensorByName(model, data, "com_shift_vel");

  double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
  GetChassisHeading(data, hx, hy, yaw_angle);
  double lx = -hy;
  double ly = hx;

  // Frame roll & CoM inverted-pendulum state
  double v_forward = chassis_vel[0] * hx + chassis_vel[1] * hy;
  double roll_lat = chassis_up[0] * lx + chassis_up[1] * ly;
  double frame_roll_angle = std::atan2(roll_lat, std::max(0.1, chassis_up[2]));
  double roll_rate = chassis_angvel[0] * hx + chassis_angvel[1] * hy;

  double com_lat_offset = (total_com[0] - chassis_pos[0]) * lx +
                          (total_com[1] - chassis_pos[1]) * ly;
  double com_height = std::max(0.15, total_com[2]);
  double pend_angle = std::atan2(com_lat_offset, com_height);

  double v_com_lat = (total_com_vel[0] - chassis_vel[0]) * lx +
                     (total_com_vel[1] - chassis_vel[1]) * ly;
  double v_com_z = total_com_vel[2];
  double r_sq = com_lat_offset * com_lat_offset + com_height * com_height;
  double pend_rate = (v_com_lat * com_height - com_lat_offset * v_com_z) / r_sq;

  // Configurable parameters from GUI sliders
  double target_speed = std::max(1.2, parameters_[0]);
  double lookahead_dist = std::max(0.4, parameters_[1]);
  double turn_angle_rad = parameters_[2] * kDeg2Rad;
  double spline_length = std::max(2.0, parameters_[3]);

  // Upright-first gate: when tilted, suppress path tracking so slide mass +
  // front wheel prioritize recovering upright balance before returning to track
  double upright_gate = std::exp(-14.0 * frame_roll_angle * frame_roll_angle);
  double lean_gate = std::exp(-18.0 * frame_roll_angle * frame_roll_angle);

  double kappa = turn_angle_rad / spline_length;
  double target_lean = lean_gate * std::atan2(v_forward * v_forward * kappa, kGravity);

  // ---------- Residuals 0..1: Balance Priority (Frame + CoM Pendulum) ----------
  double frame_lean_err = frame_roll_angle - target_lean;
  double pend_err = pend_angle - target_lean;
  residual[counter++] = 1.60 * frame_lean_err + 0.45 * roll_rate;
  residual[counter++] = 1.80 * pend_err + 0.55 * pend_rate;

  // ---------- Residual 2: Forward Speed (keeps front-wheel steer authority) ----------
  residual[counter++] = v_forward - target_speed;

  // Find closest point along the world-anchored spline
  double best_s = 0.0;
  double best_dist_sq = 1e18;
  constexpr int kSearchSteps = 24;
  for (int i = 0; i <= kSearchSteps; ++i) {
    double s = spline_length * static_cast<double>(i) / static_cast<double>(kSearchSteps);
    double sx = 0.0, sy = 0.0, syaw = 0.0;
    EvalSplineAtS(task_->anchor_x_, task_->anchor_y_, task_->anchor_yaw_,
                  kappa, s, sx, sy, syaw);
    double dx = chassis_pos[0] - sx;
    double dy = chassis_pos[1] - sy;
    double d_sq = dx * dx + dy * dy;
    if (d_sq < best_dist_sq) {
      best_dist_sq = d_sq;
      best_s = s;
    }
  }

  double s_target = std::min(spline_length, best_s + lookahead_dist);
  double target_x = 0.0, target_y = 0.0, target_yaw = 0.0;
  EvalSplineAtS(task_->anchor_x_, task_->anchor_y_, task_->anchor_yaw_,
                kappa, s_target, target_x, target_y, target_yaw);

  // ---------- Residuals 3..4: Positional Tracking Cost (gated by uprightness) ----------
  residual[counter++] = upright_gate * (chassis_pos[0] - target_x);
  residual[counter++] = upright_gate * (chassis_pos[1] - target_y);

  // ---------- Residual 5: Orientation Tracking Cost (gated by uprightness) ----------
  residual[counter++] = upright_gate * WrapAngle(yaw_angle - target_yaw);

  // ---------- Residual 6: Light CoM Slider Centering (free to slide for balance) ----------
  residual[counter++] = 0.10 * com_shift_pos + 0.15 * com_shift_vel;

  // ---------- Residual 7: Light Steering Velocity Damping (free angle to counter-steer) ----------
  residual[counter++] = 0.08 * steer_vel;

  CheckSensorDim(model, counter);
}

void BiCycleStable::TransitionLocked(mjModel* model, mjData* data) {
  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
  GetChassisHeading(data, hx, hy, yaw_angle);

  double turn_angle_rad = parameters[2] * kDeg2Rad;
  double spline_length = std::max(2.0, parameters[3]);
  int num_samples = std::clamp(static_cast<int>(std::round(parameters[4])), 3, kMaxSplineMarkers);
  double kappa = turn_angle_rad / spline_length;

  // Anchor spline on initial load or simulation reset
  if (!initialized_ || data->time < last_time_) {
    anchor_x_ = chassis_pos[0];
    anchor_y_ = chassis_pos[1];
    anchor_yaw_ = yaw_angle;
    initialized_ = true;
  }
  last_time_ = data->time;

  // Re-anchor smoothly when the bicycle reaches the end of the current spline
  double end_x = 0.0, end_y = 0.0, end_yaw = 0.0;
  EvalSplineAtS(anchor_x_, anchor_y_, anchor_yaw_, kappa, spline_length,
                end_x, end_y, end_yaw);
  if (std::hypot(chassis_pos[0] - end_x, chassis_pos[1] - end_y) < 0.75) {
    anchor_x_ = chassis_pos[0];
    anchor_y_ = chassis_pos[1];
    anchor_yaw_ = yaw_angle;
  }

  // Update visible spline tracking positions + orientations in the editor
  for (int i = 0; i < kMaxSplineMarkers; ++i) {
    char body_name[32];
    std::snprintf(body_name, sizeof(body_name), "spline_pt_%d", i);
    int body_id = mj_name2id(model, mjOBJ_BODY, body_name);
    if (body_id < 0) continue;

    int mocap_id = model->body_mocapid[body_id];
    if (mocap_id < 0) continue;

    if (i < num_samples) {
      double s = spline_length * static_cast<double>(i + 1) / static_cast<double>(num_samples);
      double px = 0.0, py = 0.0, pyaw = 0.0;
      EvalSplineAtS(anchor_x_, anchor_y_, anchor_yaw_, kappa, s, px, py, pyaw);

      data->mocap_pos[3 * mocap_id + 0] = px;
      data->mocap_pos[3 * mocap_id + 1] = py;
      data->mocap_pos[3 * mocap_id + 2] = 0.03;

      data->mocap_quat[4 * mocap_id + 0] = std::cos(0.5 * pyaw);
      data->mocap_quat[4 * mocap_id + 1] = 0.0;
      data->mocap_quat[4 * mocap_id + 2] = 0.0;
      data->mocap_quat[4 * mocap_id + 3] = std::sin(0.5 * pyaw);
    } else {
      data->mocap_pos[3 * mocap_id + 0] = 0.0;
      data->mocap_pos[3 * mocap_id + 1] = 0.0;
      data->mocap_pos[3 * mocap_id + 2] = -10.0;
    }
  }
}

}  // namespace mjpc