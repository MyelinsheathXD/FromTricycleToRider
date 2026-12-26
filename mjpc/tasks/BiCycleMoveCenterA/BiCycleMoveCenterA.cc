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

#include "mjpc/tasks/BiCycleMoveCenterA/BiCycleMoveCenterA.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <absl/random/random.h>
#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {
constexpr double kWheelbase = 0.914;          // rear (-0.314) to front (+0.600)
constexpr double kGravity = 9.81;
constexpr double kGoalReachRadius = 0.65;     // meters: direct hit tolerance
constexpr double kOrbitZoneRadius = 1.85;     // meters: "near target" orbit detection radius
constexpr double kMaxOrbitDuration = 2.5;     // seconds: respawn if circling nearby this long
constexpr double kLogIntervalSec = 0.1;       // 10 times per second (10 Hz)

double WrapAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

// Extract horizontal forward unit vector (hx, hy) and yaw directly from qpos quaternion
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
}  // namespace

std::string BiCycleMoveCenterA::XmlPath() const {
  return GetModelPath("BiCycleMoveCenterA/task.xml");
}

std::string BiCycleMoveCenterA::XmlPath2() const {
  return GetModelPath("BiCycleMoveCenterA/task.xml");
}

std::string BiCycleMoveCenterA::Name() const {
  return "BiCycleMoveCenterA";
}

void BiCycleMoveCenterA::ResidualFn::Residual(const mjModel* model,
                                               const mjData* data,
                                               double* residual) const {
  int counter = 0;

  // 1. Read body, subtree CoM, joint, and mocap target sensors
  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_up = SensorByName(model, data, "chassis_up");
  double* chassis_vel = SensorByName(model, data, "chassis_vel");
  double* chassis_angvel = SensorByName(model, data, "chassis_angvel");
  double* total_com = SensorByName(model, data, "total_com");
  double* total_com_vel = SensorByName(model, data, "total_com_vel");
  double* target = SensorByName(model, data, "target");
  double steer_angle = *SensorByName(model, data, "steer_angle");
  double com_shift_pos = *SensorByName(model, data, "com_shift_pos");
  double com_shift_vel = *SensorByName(model, data, "com_shift_vel");

  // Compute unit horizontal forward (hx, hy) and left (lx, ly) vectors from qpos
  double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
  GetChassisHeading(data, hx, hy, yaw_angle);
  double lx = -hy;
  double ly = hx;

  // Current velocities and exact chassis roll angle relative to ground normal
  double v_forward = chassis_vel[0] * hx + chassis_vel[1] * hy;
  double v_lateral = chassis_vel[0] * lx + chassis_vel[1] * ly;
  double roll_lat = chassis_up[0] * lx + chassis_up[1] * ly;
  double frame_roll_angle = std::atan2(roll_lat, std::max(0.1, chassis_up[2]));
  double roll_rate = chassis_angvel[0] * hx + chassis_angvel[1] * hy;

  // 2. Vector and bearing from bicycle to mocap target
  double dx_goal = target[0] - chassis_pos[0];
  double dy_goal = target[1] - chassis_pos[1];
  double dist_to_goal = std::hypot(dx_goal, dy_goal);
  double goal_bearing = std::atan2(dy_goal, dx_goal);
  double heading_err = WrapAngle(goal_bearing - yaw_angle);
  double abs_heading_err = std::abs(heading_err);

  // Slider parameters
  double user_vel = parameters_[0];
  double user_min_radius = std::max(0.8, parameters_[1]);

  // Smoothly gate pursuit turning until bicycle is reasonably upright
  double balance_gate = std::exp(-10.0 * frame_roll_angle * frame_roll_angle);

  // Smoothly allow slightly tighter radius when close & misaligned (no hard jumps)
  double close_blend =
      std::exp(-std::pow(dist_to_goal / (1.35 * user_min_radius), 2.0)) *
      std::tanh(1.5 * abs_heading_err);
  double effective_min_radius =
      user_min_radius * (1.0 - 0.35 * close_blend);
  double kappa_max = 1.0 / std::max(0.65, effective_min_radius);

  // Smooth pursuit curvature toward target (continuous derivative for iLQG)
  double lookahead = std::clamp(dist_to_goal, 0.8, 3.0);
  double kappa_raw = 2.0 * std::sin(0.5 * heading_err) / lookahead * 2.0;
  double desired_kappa =
      balance_gate * kappa_max * std::tanh(kappa_raw / kappa_max);

  // Smooth speed profile: maintain enough forward speed (~1.1 m/s min) for gyroscopic stability
  double turn_factor = std::exp(-1.2 * std::abs(desired_kappa));
  double dist_factor = std::tanh(0.85 * dist_to_goal);
  double v_ref = std::max(1.05, user_vel * (0.55 + 0.45 * turn_factor) * (0.65 + 0.35 * dist_factor));
  double desired_yaw_rate = v_ref * desired_kappa;

  // front_assembly_8 steer_17 axis is (-0.2588, 0, +0.9659) (+Z up):
  // positive steer_angle turns front wheel left (+kappa).
  double ref_steer = std::atan(kWheelbase * desired_kappa);

  // 3. Inverted-Pendulum CoM Vector & Angular Rate relative to wheel contact line
  double com_lat_offset = (total_com[0] - chassis_pos[0]) * lx +
                          (total_com[1] - chassis_pos[1]) * ly;
  double com_height = std::max(0.15, total_com[2]);
  double pend_angle = std::atan2(com_lat_offset, com_height);

  double v_com_lat = (total_com_vel[0] - chassis_vel[0]) * lx +
                     (total_com_vel[1] - chassis_vel[1]) * ly;
  double v_com_z = total_com_vel[2];
  double r_sq = com_lat_offset * com_lat_offset + com_height * com_height;
  double pend_rate = (v_com_lat * com_height - com_lat_offset * v_com_z) / r_sq;

  // Equilibrium lean angle balances gravity with turn centripetal acceleration
  double target_pend_angle = std::atan2(v_ref * desired_yaw_rate, kGravity);
  double pend_err = pend_angle - target_pend_angle;

  // ---------- Residuals 0..1: XY displacement to target ----------
  double pos_scale = balance_gate / std::max(1.0, dist_to_goal / 2.5);
  residual[counter++] = pos_scale * (chassis_pos[0] - target[0]);
  residual[counter++] = pos_scale * (chassis_pos[1] - target[1]);

  // ---------- Residual 2: Heading error toward target ----------
  double heading_scale = std::clamp(dist_to_goal / 1.5, 0.25, 1.0);
  residual[counter++] = balance_gate * heading_scale * (-heading_err);

  // ---------- Residuals 3..4: Forward pursuit velocity & lateral slip ----------
  residual[counter++] = v_forward - v_ref;
  residual[counter++] = v_lateral;

  // ---------- Residuals 5..6: Smooth Damped Upright Frame & CoM Balance ----------
  residual[counter++] = 1.35 * frame_roll_angle + 0.35 * roll_rate;
  residual[counter++] = 1.15 * pend_err + 0.45 * pend_rate;

  // ---------- Residuals 7..8: Gentle Steering Feedforward & Damped CoM Centering ----------
  double com_target_pos = std::clamp(0.22 * target_pend_angle, -0.25, 0.25);
  residual[counter++] = (0.35 + 0.65 * balance_gate) * (steer_angle - ref_steer);
  residual[counter++] = 0.25 * (com_shift_pos - com_target_pos) + 0.35 * com_shift_vel;

  // ---------- Residuals 9..11: Actuator Effort [rear, steer, com_shift] ----------
  residual[counter++] = data->ctrl[0];  // CtrlRear
  residual[counter++] = data->ctrl[1];  // CtrlSteer
  residual[counter++] = data->ctrl[2];  // CtrlCoM

  CheckSensorDim(model, counter);
}

// -------- Transition for BiCycleMoveCenterA task --------
//   If bicycle reaches target OR orbits very close to target
//   for kMaxOrbitDuration seconds -> move target randomly.
// ---------------------------------------------------------
void BiCycleMoveCenterA::TransitionLocked(mjModel* model, mjData* data) {
  double* target = SensorByName(model, data, "target");
  double* chassis_pos = SensorByName(model, data, "chassis_pos");

  // Open CSV file once
  if (!log_file_) {
    log_file_ = std::fopen("bicycle_log.csv", "w");
  }

  // Handle simulation reset (time went backwards)
  if (last_sim_time_ < 0.0 || data->time < last_sim_time_) {
    close_orbit_timer_ = 0.0;
    next_log_time_ = 0.0;
    const char* header =
        "LOG_HEADER,t,pos_x,pos_y,pos_z,tgt_x,tgt_y,dist,hdg_err_deg,"
        "v_fwd,v_lat,roll_deg,roll_rate,pend_deg,steer_deg,com_pos,com_vel,"
        "ctrl_rear,ctrl_steer,ctrl_com\n";
    std::fprintf(stderr, "%s", header);
    if (log_file_) {
      std::fprintf(log_file_, "%s", header);
      std::fflush(log_file_);
    }
  }

  // Log 10 times per simulated second (every 0.1s)
  if (data->time >= next_log_time_) {
    double* chassis_up = SensorByName(model, data, "chassis_up");
    double* chassis_vel = SensorByName(model, data, "chassis_vel");
    double* chassis_angvel = SensorByName(model, data, "chassis_angvel");
    double* total_com = SensorByName(model, data, "total_com");
    double steer_angle = *SensorByName(model, data, "steer_angle");
    double com_shift_pos = *SensorByName(model, data, "com_shift_pos");
    double com_shift_vel = *SensorByName(model, data, "com_shift_vel");

    double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
    GetChassisHeading(data, hx, hy, yaw_angle);
    double lx = -hy;
    double ly = hx;

    double v_fwd = chassis_vel[0] * hx + chassis_vel[1] * hy;
    double v_lat = chassis_vel[0] * lx + chassis_vel[1] * ly;
    double roll_lat = chassis_up[0] * lx + chassis_up[1] * ly;
    double roll_rad = std::atan2(roll_lat, std::max(0.1, chassis_up[2]));
    double roll_rate = chassis_angvel[0] * hx + chassis_angvel[1] * hy;

    double com_lat_offset = (total_com[0] - chassis_pos[0]) * lx +
                            (total_com[1] - chassis_pos[1]) * ly;
    double pend_rad = std::atan2(com_lat_offset, std::max(0.15, total_com[2]));

    double dx_goal = target[0] - chassis_pos[0];
    double dy_goal = target[1] - chassis_pos[1];
    double dist_goal = std::hypot(dx_goal, dy_goal);
    double hdg_err = WrapAngle(std::atan2(dy_goal, dx_goal) - yaw_angle);

    constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
    char line[512];
    std::snprintf(
        line, sizeof(line),
        "BICYCLE_LOG,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,"
        "%.3f,%.3f,%.2f,%.3f,%.2f,%.2f,%.3f,%.3f,"
        "%.3f,%.3f,%.3f\n",
        data->time, chassis_pos[0], chassis_pos[1], chassis_pos[2],
        target[0], target[1], dist_goal, hdg_err * kRad2Deg,
        v_fwd, v_lat, roll_rad * kRad2Deg, roll_rate, pend_rad * kRad2Deg,
        steer_angle * kRad2Deg, com_shift_pos, com_shift_vel,
        data->ctrl[0], data->ctrl[1], data->ctrl[2]);

    std::fprintf(stderr, "%s", line);
    if (log_file_) {
      std::fprintf(log_file_, "%s", line);
      std::fflush(log_file_);
    }

    while (next_log_time_ <= data->time) {
      next_log_time_ += kLogIntervalSec;
    }
  }

  double dt = (last_sim_time_ >= 0.0 && data->time >= last_sim_time_)
                  ? (data->time - last_sim_time_)
                  : model->opt.timestep;
  last_sim_time_ = data->time;

  double pos_to_target[2];
  mju_sub(pos_to_target, target, chassis_pos, 2);
  double dist = mju_norm(pos_to_target, 2);

  // Accumulate time when bicycle is circling inside the close-orbit zone
  double orbit_threshold = std::max(kOrbitZoneRadius, 1.35 * parameters[1]);
  if (dist < orbit_threshold) {
    close_orbit_timer_ += dt;
  } else {
    // Decay timer smoothly if it leaves the immediate orbit zone
    close_orbit_timer_ = std::max(0.0, close_orbit_timer_ - 2.0 * dt);
  }

  if (dist < kGoalReachRadius || close_orbit_timer_ >= kMaxOrbitDuration) {
    close_orbit_timer_ = 0.0;
    absl::BitGen gen;
    double bound = std::max(2.0, parameters[2]);  // ArenaRadius slider
    for (int attempt = 0; attempt < 20; ++attempt) {
      double nx = absl::Uniform<double>(gen, -bound, bound);
      double ny = absl::Uniform<double>(gen, -bound, bound);
      if (std::hypot(nx - chassis_pos[0], ny - chassis_pos[1]) >= 2.5) {
        data->mocap_pos[0] = nx;
        data->mocap_pos[1] = ny;
        break;
      }
    }
  }
}

}  // namespace mjpc