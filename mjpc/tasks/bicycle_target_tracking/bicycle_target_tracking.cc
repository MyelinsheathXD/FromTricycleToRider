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

#include "mjpc/tasks/bicycle_target_tracking/bicycle_target_tracking.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {
constexpr double kGravity = 9.81;
constexpr double kRadToDeg = 180.0 / mjPI;
constexpr double kWheelbase = 0.864;  // rear (-0.314) to front (~+0.55)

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
}  // namespace

std::string BicycleTargetTracking::XmlPath() const {
  return GetModelPath("bicycle_target_tracking/task.xml");
}

std::string BicycleTargetTracking::XmlPath2() const {
  return GetModelPath("bicycle_target_tracking/task.xml");
}

std::string BicycleTargetTracking::Name() const {
  return "Bicycle Target Tracking";
}

void BicycleTargetTracking::ResidualFn::Residual(const mjModel* model,
                                               const mjData* data,
                                               double* residual) const {
  int counter = 0;

  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_up = SensorByName(model, data, "chassis_up");
  double* chassis_vel = SensorByName(model, data, "chassis_vel");
  double* chassis_angvel = SensorByName(model, data, "chassis_angvel");
  double* total_com = SensorByName(model, data, "total_com");
  double* total_com_vel = SensorByName(model, data, "total_com_vel");
  double com_shift_pos = *SensorByName(model, data, "com_shift_pos");
  double com_shift_vel = *SensorByName(model, data, "com_shift_vel");
  double* front_wheel_pos = SensorByName(model, data, "front_wheel_pos");

  // 1 scalar: relative front wheel steering angle (rad) & angular rate (rad/s)
  double rel_front_wheel_angle = *SensorByName(model, data, "steer_angle");
  double rel_front_wheel_vel = *SensorByName(model, data, "steer_vel");

  // 3 x 3D vectors: orthogonal axes [x, y, z] of the entire front wheel trunk
  double* front_trunk_x = SensorByName(model, data, "front_trunk_x");
  double* front_trunk_y = SensorByName(model, data, "front_trunk_y");
  double* front_trunk_z = SensorByName(model, data, "front_trunk_z");
  (void)front_trunk_x;
  (void)front_trunk_z;

  // Target mocap position (mocap body 0)
  double target_x = data->mocap_pos[0];
  double target_y = data->mocap_pos[1];

  // Forward unit vector (hx, hy) and left-lateral unit vector (lx, ly)
  double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
  GetChassisHeading(data, hx, hy, yaw_angle);
  double lx = -hy;
  double ly = hx;

  // Vector from front wheel to target
  double dx = target_x - front_wheel_pos[0];
  double dy = target_y - front_wheel_pos[1];
  double dist_to_target = std::hypot(dx, dy);
  double bearing_err = WrapAngle(std::atan2(dy, dx) - yaw_angle);

  // ---------- Residuals 0..1: Upright & Stability-Gated Balance (Balance) ----------
  double v_forward = chassis_vel[0] * hx + chassis_vel[1] * hy;
  double roll_lat = chassis_up[0] * lx + chassis_up[1] * ly;
  double frame_roll_angle = std::atan2(roll_lat, std::max(0.1, chassis_up[2]));
  double left_roll_rate = -(chassis_angvel[0] * hx + chassis_angvel[1] * hy);

  double com_lat_offset = (total_com[0] - chassis_pos[0]) * lx +
                          (total_com[1] - chassis_pos[1]) * ly;
  // Keep true CoM height & vertical velocity active at steep lean angles
  double com_height = std::max(0.05, total_com[2]);
  double pend_angle = std::atan2(com_lat_offset, com_height);

  double v_com_lat = (total_com_vel[0] - chassis_vel[0]) * lx +
                     (total_com_vel[1] - chassis_vel[1]) * ly;
  double v_com_z = total_com_vel[2];
  double r_sq = com_lat_offset * com_lat_offset + com_height * com_height;
  double pend_rate = (v_com_lat * com_height - com_lat_offset * v_com_z) / r_sq;

  // Gate desired lean aggressively when roll or roll rate approaches limits
  double instability = std::abs(frame_roll_angle) / 0.34 + std::abs(left_roll_rate) / 1.35;
  double stability_gate = std::clamp(1.0 - 0.75 * instability, 0.15, 1.0);

  // Cap lookahead distance so 60-135m targets still produce steady turn curvature
  double lookahead_dist = std::min(dist_to_target, 16.0);
  double lookahead_floor = std::max(2.0, 0.50 * std::max(0.0, v_forward));
  double effective_dist = std::hypot(lookahead_dist, lookahead_floor);
  double req_curvature = 2.0 * std::sin(bearing_err) / effective_dist;
  if (std::abs(bearing_err) > 0.5 * mjPI) {
    double back_sign = (bearing_err >= 0.0) ? 1.0 : -1.0;
    req_curvature = back_sign * std::max(std::abs(req_curvature), 0.45);
  }
  double curvature_est = std::clamp(req_curvature, -0.50, 0.50);

  // Keep target lean within ~19 deg (0.33 rad) so CoM slider + fork can always recover
  double raw_target_lean = std::atan2(v_forward * v_forward * curvature_est, kGravity);
  double target_lean = stability_gate * std::clamp(raw_target_lean, -0.33, 0.33);

  // Feedforward steady-state turn steering + counter-steering roll damping
  double expected_steer = std::atan(kWheelbase * curvature_est);
  double steer_align_err =
      (rel_front_wheel_angle - expected_steer) - 1.35 * (frame_roll_angle - target_lean);
  double trunk_roll_err = front_trunk_y[2];

  residual[counter++] = 2.20 * (frame_roll_angle - target_lean) + 0.85 * left_roll_rate + 0.15 * trunk_roll_err;
  residual[counter++] = 2.30 * (pend_angle - target_lean) + 0.80 * pend_rate - 0.10 * steer_align_err + 0.05 * rel_front_wheel_vel;

  // ---------- Residuals 2..3: Chase Target Position (TargetChase) ----------
  double dir_x = (dist_to_target > 1e-4) ? (dx / dist_to_target) : hx;
  double dir_y = (dist_to_target > 1e-4) ? (dy / dist_to_target) : hy;
  double carrot_x = front_wheel_pos[0] + lookahead_dist * dir_x;
  double carrot_y = front_wheel_pos[1] + lookahead_dist * dir_y;

  double dist_scale = stability_gate / std::max(1.5, lookahead_dist / 3.0);
  residual[counter++] = dist_scale * (front_wheel_pos[0] - carrot_x);
  residual[counter++] = dist_scale * (front_wheel_pos[1] - carrot_y);

  // ---------- Residual 4: High-Speed Straightaway & Cornering Speed ----------
  double max_target_speed = std::clamp(parameters_[0], 1.5, 28.0);
  double min_turn_speed = std::min(max_target_speed, 2.80);

  // Smooth cosine-squared taper so off-axis spawns decelerate gradually
  constexpr double kMaxTurnAngle = 1.85;  // ~106 deg
  double norm_angle = std::min(1.0, std::abs(bearing_err) / kMaxTurnAngle);
  double cos_half = std::cos(0.5 * mjPI * norm_angle);
  double angle_factor = cos_half * cos_half;

  double abs_kappa = std::abs(curvature_est);
  double curv_safe_speed = (abs_kappa > 0.02)
                               ? std::sqrt(5.50 / abs_kappa)
                               : max_target_speed;

  double approach_cap = std::max(5.5, 2.0 * std::sqrt(std::max(0.5, dist_to_target)));

  double desired_speed =
      min_turn_speed + (max_target_speed - min_turn_speed) * angle_factor;
  double target_speed = std::clamp(
      std::min({desired_speed, curv_safe_speed, approach_cap}),
      min_turn_speed, max_target_speed);

  residual[counter++] = v_forward - target_speed;

  // ---------- Residual 5: CoM Slider Centering, Damping & Soft Rail Barrier ----------
  double rail_excess = std::max(0.0, std::abs(com_shift_pos) - 0.21);
  double rail_barrier = (com_shift_pos >= 0.0 ? 1.0 : -1.0) * 18.0 * rail_excess * rail_excess;
  residual[counter++] = 0.45 * com_shift_pos + 0.30 * com_shift_vel + rail_barrier;

  // ---------- Residuals 6..8: Actuator Effort (ControlEffort) ----------
  // Allow braking when upright, but heavily penalize braking while leaned over
  double roll_brake_guard = 1.0 + 30.0 * frame_roll_angle * frame_roll_angle;
  double drive_pen = (data->ctrl[0] < 0.0)
                         ? (0.75 * roll_brake_guard * data->ctrl[0])
                         : (0.14 * data->ctrl[0]);
  residual[counter++] = drive_pen;            // rear_drive
  residual[counter++] = 0.18 * data->ctrl[1];  // steer_ctrl_29
  residual[counter++] = 0.25 * data->ctrl[2];  // com_shift_drive

  CheckSensorDim(model, counter);
}

void BicycleTargetTracking::TransitionLocked(mjModel* model, mjData* data) {
  double* front_wheel_pos = SensorByName(model, data, "front_wheel_pos");
  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_up = SensorByName(model, data, "chassis_up");
  double* chassis_vel = SensorByName(model, data, "chassis_vel");
  double* chassis_angvel = SensorByName(model, data, "chassis_angvel");
  double* total_com = SensorByName(model, data, "total_com");
  double steer_angle = *SensorByName(model, data, "steer_angle");
  double com_shift = *SensorByName(model, data, "com_shift_pos");

  double hx = 1.0, hy = 0.0, yaw_angle = 0.0;
  GetChassisHeading(data, hx, hy, yaw_angle);
  double lx = -hy;
  double ly = hx;

  // Check if auto-respawn is enabled via slider parameter[1] (>= 0.5)
  bool auto_respawn = (parameters.size() > 1) ? (parameters[1] >= 0.5) : true;
  double max_spawn_dist = (parameters.size() > 2) ? std::max(10.0, parameters[2]) : 60.0;

  // 2D horizontal distance between front wheel center and target
  double dx = data->mocap_pos[0] - front_wheel_pos[0];
  double dy = data->mocap_pos[1] - front_wheel_pos[1];
  double front_dist = std::hypot(dx, dy);

  // Reset timer if simulation was restarted
  if (data->time < last_log_time_) {
    last_log_time_ = -1.0;
    waypoint_index_ = 0;
  }

  // Log diagnostics once every 1.0 second of simulation time
  if (last_log_time_ < 0.0 || (data->time - last_log_time_) >= 1.0) {
    if (last_log_time_ < 0.0) {
      std::printf(
          "Params: [0]=%.2f [1]=%.2f [2]=%.2f (max_spawn=%.2f)\n",
          parameters.size() > 0 ? parameters[0] : -1.0,
          parameters.size() > 1 ? parameters[1] : -1.0,
          parameters.size() > 2 ? parameters[2] : -1.0, max_spawn_dist);
      std::printf(
          "t(s) | wp | front(x,y)      | target(x,y)     | f_dist | bear(deg) | "
          "vfwd | roll(deg) | r_rate | pend(deg) | steer(deg) | com_y | "
          "ctrl(drv,str,com)\n");
    }
    last_log_time_ = data->time;

    double v_forward = chassis_vel[0] * hx + chassis_vel[1] * hy;
    double roll_lat = chassis_up[0] * lx + chassis_up[1] * ly;
    double roll_deg = std::atan2(roll_lat, std::max(0.1, chassis_up[2])) * kRadToDeg;
    double roll_rate = -(chassis_angvel[0] * hx + chassis_angvel[1] * hy);
    double com_lat = (total_com[0] - chassis_pos[0]) * lx +
                     (total_com[1] - chassis_pos[1]) * ly;
    double pend_deg = std::atan2(com_lat, std::max(0.15, total_com[2])) * kRadToDeg;
    double bearing_deg = WrapAngle(std::atan2(dy, dx) - yaw_angle) * kRadToDeg;

    std::printf(
        "%5.2f | %2d | (%6.2f,%6.2f) | (%6.2f,%6.2f) | %6.2f | %9.1f | "
        "%4.2f | %9.1f | %6.2f | %9.1f | %10.1f | %5.2f | (%5.2f,%5.2f,%5.2f)\n",
        data->time, waypoint_index_, front_wheel_pos[0], front_wheel_pos[1],
        data->mocap_pos[0], data->mocap_pos[1], front_dist, bearing_deg,
        v_forward, roll_deg, roll_rate, pend_deg, steer_angle * kRadToDeg,
        com_shift, data->ctrl[0], data->ctrl[1], data->ctrl[2]);
    std::fflush(stdout);
  }

  // Advance waypoint immediately when front wheel enters < 1.25 m radius
  if (auto_respawn && front_dist < 1.25) {
    ++waypoint_index_;

    static thread_local std::mt19937 rng{std::random_device{}()};
    std::uniform_real_distribution<double> unit_dist(0.0, 1.0);
    std::uniform_real_distribution<double> world_angle_dist(-mjPI, mjPI);

    // Enforce long minimum distance so the bike builds high straight-line velocity
    double min_spawn_radius = std::max(15.0, 0.35 * max_spawn_dist);
    double r_min_sq = min_spawn_radius * min_spawn_radius;
    double r_max_sq = max_spawn_dist * max_spawn_dist;
    double rand_dist = std::sqrt(r_min_sq + unit_dist(rng) * (r_max_sq - r_min_sq));
    double rand_theta = world_angle_dist(rng);

    data->mocap_pos[0] = front_wheel_pos[0] + rand_dist * std::cos(rand_theta);
    data->mocap_pos[1] = front_wheel_pos[1] + rand_dist * std::sin(rand_theta);
    data->mocap_pos[2] = 0.30;

    std::printf(">>> [WP %d HIT at t=%.2fs] New target -> (%.2f, %.2f) [dist=%.2f, theta=%.1f deg]\n",
                waypoint_index_, data->time, data->mocap_pos[0],
                data->mocap_pos[1], rand_dist, rand_theta * kRadToDeg);
    std::fflush(stdout);
  }
}

}  // namespace mjpc