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

#include "mjpc/tasks/tricycle_target_tracking/tricycle_target_tracking.h"

#include <algorithm>
#include <cmath>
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

std::string TricycleTargetTracking::XmlPath() const {
  return GetModelPath("tricycle_target_tracking/task.xml");
}

std::string TricycleTargetTracking::XmlPath2() const {
  return GetModelPath("tricycle_target_tracking/task.xml");
}

std::string TricycleTargetTracking::Name() const {
  return "Tricycle Target Tracking";
}

void TricycleTargetTracking::ResidualFn::Residual(const mjModel* model,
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

  // 2. Vector and bearing from tricycle to mocap target
  double dx_goal = target[0] - chassis_pos[0];
  double dy_goal = target[1] - chassis_pos[1];
  double dist_to_goal = std::hypot(dx_goal, dy_goal);
  double goal_bearing = std::atan2(dy_goal, dx_goal);
  double heading_err = WrapAngle(goal_bearing - yaw_angle);
  double abs_heading_err = std::abs(heading_err);

  // Slider parameters
  double user_vel = parameters_[0];
  double user_min_radius = std::max(0.5, parameters_[1]);

  // Gate pursuit turning until tricycle is reasonably upright so it balances first
  double balance_gate = std::exp(-12.0 * frame_roll_angle * frame_roll_angle);

  // Detect when the target lies inside or right on the minimum turning circle
  bool inside_turn_circle =
      (dist_to_goal < 1.35 * user_min_radius) && (abs_heading_err > 0.60);

  // Allow tighter turning radius when close and misaligned
  double effective_min_radius =
      inside_turn_circle ? std::max(0.50, 0.55 * user_min_radius) : user_min_radius;
  double kappa_max = 1.0 / effective_min_radius;

  // Desired turning curvature toward target
  double kappa_raw = (dist_to_goal > 0.25)
                         ? (2.0 * std::sin(heading_err) / std::max(dist_to_goal, 0.6))
                         : 0.0;
  if (abs_heading_err > 0.45) {
    kappa_raw = 2.2 * heading_err;
  }

  // Break infinite-orbit symmetry when target is perpendicular and close
  if (dist_to_goal < 1.15 * user_min_radius && abs_heading_err > 1.20) {
    kappa_raw *= 0.45;
  }

  double desired_kappa = balance_gate * std::clamp(kappa_raw, -kappa_max, kappa_max);

  // Slow down during tight turns so the tricycle can tighten its radius
  double min_turn_speed = inside_turn_circle ? 0.35 : 0.85;
  double turn_speed_cap = (std::abs(desired_kappa) > 1e-4)
                              ? std::sqrt(0.24 * kGravity / std::abs(desired_kappa))
                              : user_vel;
  double v_ref = (abs_heading_err > 0.35)
                     ? std::clamp(turn_speed_cap, min_turn_speed, std::min(1.25, user_vel))
                     : std::min(user_vel, std::max(0.55, 1.25 * dist_to_goal));
  double desired_yaw_rate = v_ref * desired_kappa;

  // front_assembly_8 has quat="-1 0 0 0" (Z-axis flipped downward), so left turn (+kappa)
  // corresponds to negative steer_17 angle.
  double ref_steer = -std::atan(kWheelbase * desired_kappa);

  // 3. Inverted-Pendulum CoM Vector & Exact Angular Rate relative to wheel contact line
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

  double steep_pend_err = pend_err + 8.0 * pend_err * pend_err * pend_err;
  double steep_frame_err =
      frame_roll_angle + 6.0 * frame_roll_angle * frame_roll_angle * frame_roll_angle;

  // ---------- Residuals 0..1: XY displacement to target ----------
  double pos_scale = balance_gate / std::max(1.0, dist_to_goal / 2.5);
  residual[counter++] = pos_scale * (chassis_pos[0] - target[0]);
  residual[counter++] = pos_scale * (chassis_pos[1] - target[1]);

  // ---------- Residual 2: Heading error toward target ----------
  double heading_scale = std::clamp(dist_to_goal / 1.2, 0.25, 1.0);
  residual[counter++] = balance_gate * heading_scale * (-heading_err);

  // ---------- Residuals 3..4: Forward pursuit velocity & lateral slip ----------
  residual[counter++] = v_forward - v_ref;
  residual[counter++] = v_lateral;

  // ---------- Residuals 5..6: Upright Chassis & Inverted-Pendulum CoM Balance ----------
  residual[counter++] = 1.6 * steep_frame_err + 0.20 * roll_rate;
  residual[counter++] = steep_pend_err + 0.35 * pend_rate;

  // ---------- Residuals 7..8: Pursuit Steering & Lateral CoM Centering ----------
  residual[counter++] = (0.30 + 1.20 * balance_gate) * (steer_angle - ref_steer);
  residual[counter++] = 0.03 * com_shift_pos + 0.06 * com_shift_vel;

  // ---------- Residuals 9..11: Actuator Effort [rear, steer, com_shift] ----------
  residual[counter++] = data->ctrl[0];  // CtrlRear
  residual[counter++] = data->ctrl[1];  // CtrlSteer
  residual[counter++] = data->ctrl[2];  // CtrlCoM

  CheckSensorDim(model, counter);
}

// -------- Transition for TricycleTargetTracking task --------
//   If tricycle reaches target OR orbits very close to target
//   for kMaxOrbitDuration seconds -> move target randomly.
// ---------------------------------------------------------
void TricycleTargetTracking::TransitionLocked(mjModel* model, mjData* data) {
  double* target = SensorByName(model, data, "target");
  double* chassis_pos = SensorByName(model, data, "chassis_pos");

  // Handle simulation reset (time went backwards)
  if (last_sim_time_ < 0.0 || data->time < last_sim_time_) {
    close_orbit_timer_ = 0.0;
  }
  double dt = (last_sim_time_ >= 0.0 && data->time >= last_sim_time_)
                  ? (data->time - last_sim_time_)
                  : model->opt.timestep;
  last_sim_time_ = data->time;

  double pos_to_target[2];
  mju_sub(pos_to_target, target, chassis_pos, 2);
  double dist = mju_norm(pos_to_target, 2);

  // Accumulate time when tricycle is circling inside the close-orbit zone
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