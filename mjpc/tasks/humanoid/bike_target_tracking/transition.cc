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
#include <cmath>
#include <cstdio>
#include <random>
#include <tuple>

#include <mujoco/mujoco.h>
#include "mjpc/utilities.h"

namespace mjpc::humanoid {
namespace {
double WrapAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

double Lerp(double a, double b, double alpha) {
  return a + alpha * (b - a);
}
}  // namespace

void HumanoidBikeTargetTracking::TransitionLocked(mjModel* model, mjData* d) {
  using namespace bikedyma_tarbreak_detail;

  constexpr int kNumHumanoidMocap = 16;

  int start = MotionStartIndex(mode);
  int length = MotionLength(mode);

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");

  // Compute raw bike forward yaw strictly in the world horizontal plane (world Z-up)
  double raw_bike_yaw = 0.0;
  if (bike_id >= 0) {
    const double* bike_quat = d->xquat + 4 * bike_id;
    const double local_x[3] = {1.0, 0.0, 0.0};
    double world_x[3];
    mju_rotVecQuat(world_x, local_x, bike_quat);
    world_x[2] = 0.0;
    double horiz_len = mju_norm3(world_x);
    if (horiz_len > 1e-6) {
      world_x[0] /= horiz_len;
      world_x[1] /= horiz_len;
      raw_bike_yaw = std::atan2(world_x[1], world_x[0]);
    }
  }

  if (residual_.current_mode_ != mode || d->time == 0.0) {
    residual_.current_mode_ = mode;
    residual_.reference_time_ = d->time;
    residual_.prevkeyframe = start;
    // Initialize state-machine slots in userdata[10..16]
    d->userdata[10] = 0.0;           // lerped_bike_lean_deg
    d->userdata[11] = 2.0;           // lerped_target_vel (m/s)
    d->userdata[12] = 0.0;           // lerped_steer_deg
    d->userdata[13] = 0.0;           // post-hit cooldown timer
    d->userdata[14] = 0.0;           // startup balance-ready timer
    d->userdata[15] = 0.0;           // navigation_enabled flag
    d->userdata[16] = raw_bike_yaw;  // smoothed bike forward yaw (rad)
    // Initialize previous controls for delta-u smoothness cost (userdata[17..39])
    for (int i = 0; i < 23 && (17 + i) < model->nuserdata; ++i) {
      d->userdata[17 + i] = 0.0;
    }
    // Initialize low-pass filtered COM velocity for vibration penalty (userdata[40..42])
    if (model->nuserdata >= 43) {
      d->userdata[40] = 0.0;
      d->userdata[41] = 0.0;
      d->userdata[42] = 0.0;
    }
  }

  // Update slow low-pass filter of system COM velocity (intentional shifts pass through; vibrations diverge).
  if (model->nuserdata >= 43 && bike_id >= 0) {
    mjtNum com_vel_6d[6] = {0};
    mj_objectVelocity(model, d, mjOBJ_BODY, bike_id, com_vel_6d, /*flg_local=*/0);
    constexpr double kComVelFilterAlpha = 0.04;
    d->userdata[40] = Lerp(d->userdata[40], com_vel_6d[3], kComVelFilterAlpha);
    d->userdata[41] = Lerp(d->userdata[41], com_vel_6d[4], kComVelFilterAlpha);
    d->userdata[42] = Lerp(d->userdata[42], com_vel_6d[5], kComVelFilterAlpha);
  }

  // Low-pass filter the bike forward yaw to eliminate tracking-pose jitter.
  constexpr double kYawFilterAlpha = 0.05;
  double yaw_diff = WrapAngle(raw_bike_yaw - d->userdata[16]);
  d->userdata[16] = WrapAngle(d->userdata[16] + kYawFilterAlpha * yaw_diff);

  double t = std::fmod(d->time, length / kFps);
  double current_index = t * kFps + start;
  int last_key_index = start + length - 1;

  int key_index_0, key_index_1;
  double weight_0, weight_1;
  std::tie(key_index_0, key_index_1, weight_0, weight_1) =
      ComputeInterpolationValues(current_index, last_key_index);

  d->userdata[0] = 0.0;
  d->userdata[1] = 0.0;

  mj_markStack(d);

  // Only interpolate the 16 humanoid mocap bodies so target (index 16) is untouched.
  mjtNum* mocap_pos_0 = mj_stackAllocNum(d, 3 * kNumHumanoidMocap);
  mjtNum* mocap_pos_1 = mj_stackAllocNum(d, 3 * kNumHumanoidMocap);

  mju_scl(mocap_pos_0, model->key_mpos + model->nmocap * 3 * key_index_0,
          weight_0, 3 * kNumHumanoidMocap);
  mju_scl(mocap_pos_1, model->key_mpos + model->nmocap * 3 * key_index_1,
          weight_1, 3 * kNumHumanoidMocap);

  mju_copy(d->mocap_pos, mocap_pos_0, 3 * kNumHumanoidMocap);
  mju_addTo(d->mocap_pos, mocap_pos_1, 3 * kNumHumanoidMocap);

  // Read left/right lean command from virtual actuator (ctrlrange [-1, 1] -> [-25, 25] deg)
  constexpr double kMaxLeanDeg = 25.0;
  int lean_act_id = mj_name2id(model, mjOBJ_ACTUATOR, "lean_command");
  double lean_deg = (lean_act_id >= 0) ? (d->ctrl[lean_act_id] * kMaxLeanDeg)
                                       : parameters[6];
  const double upper_lean_rad = lean_deg * kPi / 180.0;
  constexpr double kMaxSteerBackPitchDeg = 20.0;
  double steer_frac = std::clamp(std::abs(d->userdata[12]) / 50.0, 0.0, 1.0);
  const double pitch_lean_rad =
      -(kMaxSteerBackPitchDeg * steer_frac) * kPi / 180.0;

  double QuatRot[4] = {1.0, 0.0, 0.0, 0.0};
  ComputeBikeForwardYawQuat(model, d, d->userdata[16], QuatRot);

  double body_mposM[3] = {0.0, 0.0, 0.0};
  for (int i = 0; i < kNumHumanoidMocap; i++) {
    body_mposM[0] = d->mocap_pos[i * 3 + 0];
    body_mposM[1] = d->mocap_pos[i * 3 + 1];
    body_mposM[2] = d->mocap_pos[i * 3 + 2];

    // Re-enabled from BikeDyMATar: lean upper body left/right (3-arg signature)
    if (IsUpperBodyLeanPart(BodyName(i))) {
      ApplyUpperBodyLean(body_mposM, upper_lean_rad, pitch_lean_rad);
    }

    // Rotate mocap strictly around world vertical Z-up (with unified trunk lean)
    mju_rotVecQuat(body_mposM, body_mposM, QuatRot);

    d->mocap_pos[i * 3 + 0] = body_mposM[0] + d->userdata[0];
    d->mocap_pos[i * 3 + 1] = body_mposM[1] + d->userdata[1];
    d->mocap_pos[i * 3 + 2] = body_mposM[2];
  }

  // ----- Target hit detection, random respawn & State Machine ----- //
  int target_body_id = mj_name2id(model, mjOBJ_BODY, "target");
  if (target_body_id >= 0 && bike_id >= 0) {
    int target_mocap_id = model->body_mocapid[target_body_id];
    double* front_wheel_pos = SensorByName(model, d, "front_wheel_pos");

    bool auto_respawn = (parameters.size() > 7) ? (parameters[7] >= 0.5) : true;
    double max_spawn_dist =
        (parameters.size() > 8) ? std::max(2.0, parameters[8]) : 28.0;

    if (d->time < last_log_time_) {
      last_log_time_ = -1.0;
      waypoint_index_ = 0;
    }

    double dx = d->mocap_pos[3 * target_mocap_id + 0] - front_wheel_pos[0];
    double dy = d->mocap_pos[3 * target_mocap_id + 1] - front_wheel_pos[1];
    double front_dist = std::hypot(dx, dy);

    if (auto_respawn && front_dist < 1.0) {
      ++waypoint_index_;

      static thread_local std::mt19937 rng{std::random_device{}()};
      std::uniform_real_distribution<double> unit_dist(0.0, 1.0);

      constexpr double kMinSpawnRadius = 1.5;
      double r_min_sq = kMinSpawnRadius * kMinSpawnRadius;
      double r_max_sq = max_spawn_dist * max_spawn_dist;
      double rand_dist =
          std::sqrt(r_min_sq + unit_dist(rng) * (r_max_sq - r_min_sq));

      const double* bike_quat = d->xquat + 4 * bike_id;
      const double local_x[3] = {1.0, 0.0, 0.0};
      double world_x[3];
      mju_rotVecQuat(world_x, local_x, bike_quat);
      double bike_yaw = std::atan2(world_x[1], world_x[0]);

      std::uniform_real_distribution<double> opposite_jitter_dist(
          -20.0 * kPi / 180.0, 20.0 * kPi / 180.0);
      double rand_theta = WrapAngle(bike_yaw + kPi + opposite_jitter_dist(rng));

      d->mocap_pos[3 * target_mocap_id + 0] =
          front_wheel_pos[0] + rand_dist * std::cos(rand_theta);
      d->mocap_pos[3 * target_mocap_id + 1] =
          front_wheel_pos[1] + rand_dist * std::sin(rand_theta);
      d->mocap_pos[3 * target_mocap_id + 2] = 0.30;
      front_dist = std::hypot(dx, dy);

      d->userdata[13] = 1.0;

      std::printf(
          ">>> [WP %d HIT at t=%.2fs] New target -> (%.2f, %.2f) [dist=%.2f, "
          "theta=%.1f deg]\n",
          waypoint_index_, d->time, d->mocap_pos[3 * target_mocap_id + 0],
          d->mocap_pos[3 * target_mocap_id + 1], rand_dist,
          rand_theta * 180.0 / kPi);
      std::fflush(stdout);
    }

    d->userdata[13] = std::max(0.0, d->userdata[13] - 0.04);

    const double* bike_quat = d->xquat + 4 * bike_id;
    mjtNum bike_vel[6] = {0};
    mj_objectVelocity(model, d, mjOBJ_BODY, bike_id, bike_vel, /*flg_local=*/0);
    const double* ang_vel_world = bike_vel;
    const double* lin_vel_world = bike_vel + 3;

    const double local_x[3] = {1.0, 0.0, 0.0};
    const double local_y[3] = {0.0, 1.0, 0.0};
    double world_x[3], world_y[3];
    mju_rotVecQuat(world_x, local_x, bike_quat);
    mju_rotVecQuat(world_y, local_y, bike_quat);

    double horiz_len = std::max(1e-4, std::hypot(world_x[0], world_x[1]));
    double yaw = std::atan2(world_x[1], world_x[0]);
    double yaw_rate = ang_vel_world[2];
    double bearing_err = WrapAngle(std::atan2(dy, dx) - yaw);

    constexpr double kBearingLeadTime = 0.12;
    double predicted_yaw = WrapAngle(yaw + yaw_rate * kBearingLeadTime);
    double lead_bearing_err = WrapAngle(std::atan2(dy, dx) - predicted_yaw);
    double abs_bearing = std::abs(lead_bearing_err);

    double actual_fwd_vel = std::max(0.0, mju_dot3(lin_vel_world, world_x));
    double actual_lat_vel = mju_dot3(lin_vel_world, world_y);
    double bike_roll = std::atan2(world_y[2], std::max(0.1, horiz_len));
    double abs_roll_deg = std::abs(bike_roll) * 180.0 / kPi;
    double bike_roll_vel = mju_dot3(ang_vel_world, world_x);

    // ---- 1. Startup Balance Gate ---- //
    const double kSafeRollRad = 10.0 * kPi / 180.0;
    const double kSafeRollVel = 0.65;
    const double kMinStableVel = 0.70;
    const double kBalanceReadyTime = 0.35;

    bool is_currently_balanced =
        (std::abs(bike_roll) < kSafeRollRad) &&
        (std::abs(bike_roll_vel) < kSafeRollVel) &&
        (actual_fwd_vel > kMinStableVel);

    if (d->userdata[14] < kBalanceReadyTime) {
      if (is_currently_balanced) {
        d->userdata[14] += model->opt.timestep;
      } else {
        d->userdata[14] = std::max(0.0, d->userdata[14] - 2.0 * model->opt.timestep);
      }
    }
    bool balanced_for_steering = (d->userdata[14] >= kBalanceReadyTime);
    d->userdata[15] = balanced_for_steering ? 1.0 : 0.0;

    // ---- 2. Speed & velocity-scaled steering parameters ---- //
    const double kAlignThreshRad = 8.0 * kPi / 180.0;
    const double kOppositeThreshRad = 45.0 * kPi / 180.0;
    constexpr double kSlowdownDist = 8.0;

    // Velocity-proportional steering envelope
    constexpr double kLowVelSteerRef = 1.2;     // m/s: slow speed reference
    constexpr double kHighVelSteerRef = 4.2;    // m/s: high speed reference
    constexpr double kSteerAtLowVelDeg = 42.0;  // max steer angle at slow speed
    constexpr double kSteerAtHighVelDeg = 12.0; // max steer angle at high speed

    constexpr double kMinTurnVel = 1.2;         // never target a full stop (0 m/s)
    constexpr double kTurnVel = 1.8;
    constexpr double kAlignedMaxVel = 4.0;
    constexpr double kStartupBalanceVel = 1.5;

    // Use the higher of actual or target velocity so steering stays stable while braking from high speed
    double eff_vel_for_steer = std::max(actual_fwd_vel, d->userdata[11]);
    double speed_ratio = std::clamp(
        (eff_vel_for_steer - kLowVelSteerRef) /
            (kHighVelSteerRef - kLowVelSteerRef),
        0.0, 1.0);

    // Linear lerp (no sqrt) so mid/high speed still has enough turning authority
    double steer_t = speed_ratio;
    double max_steer_at_vel =
        Lerp(kSteerAtLowVelDeg, kSteerAtHighVelDeg, steer_t);

    double roll_steer_scale =
        std::clamp((26.0 - abs_roll_deg) / 10.0, 0.0, 1.0);

    double turn_sign = (lead_bearing_err >= 0.0) ? 1.0 : -1.0;
    if (abs_bearing > 2.88) {
      turn_sign = 1.0;
    }

    double goal_vel = kStartupBalanceVel;
    double goal_steer_deg = 0.0;

    if (!balanced_for_steering) {
      goal_vel = kStartupBalanceVel;
      goal_steer_deg = 0.0;
    } else if (abs_bearing > kOppositeThreshRad) {
      goal_vel = kTurnVel;
      goal_steer_deg = turn_sign * max_steer_at_vel;
    } else if (abs_bearing > kAlignThreshRad) {
      double turn_ratio =
          std::clamp((abs_bearing - kAlignThreshRad) /
                         (kOppositeThreshRad - kAlignThreshRad),
                     0.0, 1.0);
      double align_progress = 1.0 - turn_ratio;
      goal_vel = kTurnVel + (kAlignedMaxVel - kTurnVel) * align_progress;
      goal_steer_deg = turn_sign * max_steer_at_vel * turn_ratio;
    } else if (front_dist < kSlowdownDist) {
      double dist_ratio =
          std::clamp((front_dist - 0.8) / (kSlowdownDist - 0.8), 0.0, 1.0);
      goal_vel = kTurnVel + (kAlignedMaxVel - kTurnVel) * dist_ratio;
      double steer_gain = Lerp(1.4, 0.5, steer_t);
      goal_steer_deg = std::clamp(lead_bearing_err * 180.0 / kPi * steer_gain,
                                  -max_steer_at_vel, max_steer_at_vel);
    } else {
      goal_vel = kAlignedMaxVel;
      double steer_gain = Lerp(1.4, 0.5, steer_t);
      goal_steer_deg = std::clamp(lead_bearing_err * 180.0 / kPi * steer_gain,
                                  -max_steer_at_vel, max_steer_at_vel);
    }

    // Never allow target velocity to drop to zero
    goal_vel = std::max(goal_vel, kMinTurnVel);

    goal_steer_deg = std::clamp(goal_steer_deg, -max_steer_at_vel, max_steer_at_vel);
    goal_steer_deg *= roll_steer_scale;

    // Gentle deceleration and acceleration with explicit per-second rate limits
    double vel_alpha = (goal_vel < d->userdata[11]) ? 0.04 : 0.08;
    double steer_alpha = (!balanced_for_steering) ? 0.10 : Lerp(0.14, 0.09, steer_t);

    double next_vel = Lerp(d->userdata[11], goal_vel, vel_alpha);
    constexpr double kMaxDecelPerSec = 0.8;  // m/s^2 max braking rate (slow decel)
    constexpr double kMaxAccelPerSec = 1.5;  // m/s^2 max acceleration rate
    double vel_delta = std::clamp(
        next_vel - d->userdata[11],
        -kMaxDecelPerSec * model->opt.timestep,
        kMaxAccelPerSec * model->opt.timestep);
    d->userdata[11] = std::max(kMinTurnVel, d->userdata[11] + vel_delta);

    // Also scale max steering rate inversely with speed
    double next_steer_deg = Lerp(d->userdata[12], goal_steer_deg, steer_alpha);
    double max_steer_rate_deg_per_sec = Lerp(120.0, 60.0, steer_t);
    double max_steer_step = max_steer_rate_deg_per_sec * model->opt.timestep;
    double steer_delta = std::clamp(next_steer_deg - d->userdata[12],
                                    -max_steer_step, max_steer_step);
    d->userdata[12] += steer_delta;

    // ---- 2b. Coordinated-turn + rotational-acceleration lean angle ---- //
    constexpr double kWheelbase = 0.96;
    constexpr double kGravity = 9.81;
    constexpr double kMaxAutoLeanDeg = 22.0;

    double goal_lean_deg = 0.0;
    if (balanced_for_steering) {
      double smooth_steer_rad = d->userdata[12] * kPi / 180.0;

      // 1) Steady-state centripetal lean (dominant at higher velocities)
      double a_lat_centripetal =
          (actual_fwd_vel * actual_fwd_vel * std::tan(smooth_steer_rad)) /
          kWheelbase;

      // 2) Rotational acceleration compensation (yaw-rate + steer-rate lead)
      double steer_rate_rad_s =
          (steer_delta / std::max(1e-4, model->opt.timestep)) * kPi / 180.0;
      double yaw_accel_est =
          (actual_fwd_vel * steer_rate_rad_s) / kWheelbase;

      constexpr double kYawRateGain = 0.35;   // scales steady yaw_rate * v
      constexpr double kYawAccelGain = 0.18;  // scales rotational acceleration
      double a_lat_rot_comp =
          kYawRateGain * (actual_fwd_vel * yaw_rate) +
          kYawAccelGain * yaw_accel_est;

      // 3) Low-speed static lean assist so tight slow turns still tilt the trunk
      double low_speed_blend = 1.0 - speed_ratio;  // 1 at low vel, 0 at high vel
      constexpr double kLowSpeedLeanScaleDeg = 10.0;
      double low_speed_lean_deg =
          low_speed_blend * (d->userdata[12] / kSteerAtLowVelDeg) *
          kLowSpeedLeanScaleDeg;

      double total_a_lat = a_lat_centripetal + a_lat_rot_comp;
      double turn_lean_deg =
          std::atan(total_a_lat / kGravity) * 180.0 / kPi + low_speed_lean_deg;

      // Clamp and scale down if the bike is already near its safe roll limit
      goal_lean_deg = std::clamp(turn_lean_deg, -kMaxAutoLeanDeg,
                                 kMaxAutoLeanDeg) *
                      roll_steer_scale;
    }

    double manual_lean_offset = (parameters.size() > 9) ? parameters[9] : 0.0;
    goal_lean_deg += manual_lean_offset;

    // Slightly faster lean response at higher speeds / during quick steer changes
    double lean_alpha = Lerp(0.18, 0.28, speed_ratio);
    d->userdata[10] = Lerp(d->userdata[10], goal_lean_deg, lean_alpha);

    // Compute steering grip targets before debug logging so GRIP error can be logged
    double target_steer_rad = d->userdata[12] * kPi / 180.0;
    double target_lhand[3], target_rhand[3];
    ComputeSteerGripTargets(model, d, target_steer_rad, target_lhand,
                            target_rhand);

    // ---- 3. ENHANCED DEBUG LOGGING (Bounce + Arm/Weld/Control Spikes) ---- //
    int front_tire_id = mj_name2id(model, mjOBJ_GEOM, "front_tire");
    int rear_tire_id = mj_name2id(model, mjOBJ_GEOM, "rear_tire");
    int rear_wheel_body_id = mj_name2id(model, mjOBJ_BODY, "rear_wheel");
    int front_wheel_body_id = mj_name2id(model, mjOBJ_BODY, "front_wheel");

    int front_ncon = 0, rear_ncon = 0;
    double front_fn = 0.0, front_ft = 0.0, front_dist_c = 1.0;
    double rear_fn = 0.0, rear_ft = 0.0, rear_dist_c = 1.0;

    for (int i = 0; i < d->ncon; ++i) {
      const mjContact& c = d->contact[i];
      bool is_front = (c.geom1 == front_tire_id || c.geom2 == front_tire_id);
      bool is_rear = (c.geom1 == rear_tire_id || c.geom2 == rear_tire_id);
      if (!is_front && !is_rear) continue;

      mjtNum force[6] = {0};
      mj_contactForce(model, d, i, force);
      double fn = std::abs(force[0]);
      double ft = std::hypot(force[1], force[2]);

      if (is_front) {
        front_ncon++;
        front_fn += fn;
        front_ft += ft;
        front_dist_c = std::min(front_dist_c, c.dist);
      }
      if (is_rear) {
        rear_ncon++;
        rear_fn += fn;
        rear_ft += ft;
        rear_dist_c = std::min(rear_dist_c, c.dist);
      }
    }

    // 3a. Hand weld constraint forces (pulling/pushing handlebars)
    int eq_r = mj_name2id(model, mjOBJ_EQUALITY, "right_hand_to_handlebar_two_frame");
    int eq_l = mj_name2id(model, mjOBJ_EQUALITY, "left_hand_to_handlebar_two_frame");
    double eq_r_f = 0.0, eq_l_f = 0.0;
    for (int i = 0; i < d->nefc; ++i) {
      if (d->efc_type[i] == mjCNSTR_EQUALITY) {
        int eq_id = d->efc_id[i];
        if (eq_id == eq_r) eq_r_f = std::max(eq_r_f, std::abs(d->efc_force[i]));
        if (eq_id == eq_l) eq_l_f = std::max(eq_l_f, std::abs(d->efc_force[i]));
      }
    }

    // 3b. Arm control effort & max delta-u spike
    double max_du = 0.0;
    int max_du_idx = -1;
    double r_arm_u = 0.0, l_arm_u = 0.0;
    bool has_prev_ctrl = (model->nuserdata >= 40);
    for (int i = 0; i < 23; ++i) {
      double u = d->ctrl[i];
      double du = has_prev_ctrl ? std::abs(u - d->userdata[17 + i]) : 0.0;
      if (du > max_du) {
        max_du = du;
        max_du_idx = i;
      }
      if (i >= 15 && i <= 18) r_arm_u += u * u;
      if (i >= 19 && i <= 22) l_arm_u += u * u;
    }
    r_arm_u = std::sqrt(r_arm_u);
    l_arm_u = std::sqrt(l_arm_u);
    double lean_u = (lean_act_id >= 0) ? d->ctrl[lean_act_id] : 0.0;

    // 3c. Hand-to-target grip error
    double* act_lhand = SensorByName(model, d, "actual_lhand_grip");
    double* act_rhand = SensorByName(model, d, "actual_rhand_grip");
    double lh_err = mju_dist3(act_lhand, target_lhand);
    double rh_err = mju_dist3(act_rhand, target_rhand);

    double* actual_steer_ptr = SensorByName(model, d, "steer_joint_pos");
    double actual_steer_deg = actual_steer_ptr[0] * 180.0 / kPi;
    double fz = (front_wheel_body_id >= 0) ? d->xpos[3 * front_wheel_body_id + 2] : 0.0;
    double rz = (rear_wheel_body_id >= 0) ? d->xpos[3 * rear_wheel_body_id + 2] : 0.0;

    mjtNum fw_vel[6] = {0}, rw_vel[6] = {0};
    if (front_wheel_body_id >= 0) {
      mj_objectVelocity(model, d, mjOBJ_BODY, front_wheel_body_id, fw_vel, 0);
    }
    if (rear_wheel_body_id >= 0) {
      mj_objectVelocity(model, d, mjOBJ_BODY, rear_wheel_body_id, rw_vel, 0);
    }
    double fvz = fw_vel[5];
    double rvz = rw_vel[5];

    bool bounce_event = (front_ncon == 0 || rear_ncon == 0 ||
                         std::abs(fvz) > 0.35 || std::abs(rvz) > 0.35 ||
                         front_fn > 900.0 || rear_fn > 900.0 ||
                         max_du > 0.8 || eq_r_f > 400.0 || eq_l_f > 400.0);

    if (d->time - last_log_time_ >= 0.05 || bounce_event) {
      last_log_time_ = d->time;
      std::printf(
          "[t=%6.3f]%s str=%+5.1f/%+5.1f roll=%+5.1f lean=%+4.2f | "
          "ARM(L=%.2f R=%.2f du_max=%.2f@%d) | "
          "WELD(L=%5.0f R=%5.0f) | GRIP(L=%.3f R=%.3f) | "
          "FW(c=%d z=%.3f vz=%+5.2f Fn=%5.0f) RW(c=%d z=%.3f vz=%+5.2f Fn=%5.0f)\n",
          d->time, bounce_event ? " [SPIKE]" : "        ",
          d->userdata[12], actual_steer_deg, bike_roll * 180.0 / kPi, lean_u,
          l_arm_u, r_arm_u, max_du, max_du_idx,
          eq_l_f, eq_r_f, lh_err, rh_err,
          front_ncon, fz, fvz, front_fn,
          rear_ncon, rz, rvz, rear_fn);
      std::fflush(stdout);
    }

    // Update visual steering target spheres
    int lhand_body_id = mj_name2id(model, mjOBJ_BODY, "steer_lhand_vis");
    int rhand_body_id = mj_name2id(model, mjOBJ_BODY, "steer_rhand_vis");
    if (lhand_body_id >= 0) {
      mju_copy3(model->body_pos + 3 * lhand_body_id, target_lhand);
    }
    if (rhand_body_id >= 0) {
      mju_copy3(model->body_pos + 3 * rhand_body_id, target_rhand);
    }
  }

  residual_.prevkeyframe = key_index_0;

  // Save current controls for delta-u smoothness cost in next MPC rollout
  for (int i = 0; i < 23 && (17 + i) < model->nuserdata; ++i) {
    d->userdata[17 + i] = d->ctrl[i];
  }

  mj_freeStack(d);
}

}  // namespace mjpc::humanoid
