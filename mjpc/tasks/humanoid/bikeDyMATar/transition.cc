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

#include "mjpc/tasks/humanoid/bikeDyMATar/bikeDyMATar.h"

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

void BikeDyMATar::TransitionLocked(mjModel* model, mjData* d) {
  using namespace trackbike_dyma_detail;

  constexpr int kNumHumanoidMocap = 16;

  int start = MotionStartIndex(mode);
  int length = MotionLength(mode);

  if (residual_.current_mode_ != mode || d->time == 0.0) {
    residual_.current_mode_ = mode;
    residual_.reference_time_ = d->time;
    residual_.prevkeyframe = start;
    // Initialize state-machine slots in userdata[10..15]
    d->userdata[10] = 0.0;  // lerped_bike_lean_deg
    d->userdata[11] = 2.0;  // lerped_target_vel (m/s) - matches TrackbikeDyMA default
    d->userdata[12] = 0.0;  // lerped_steer_deg
    d->userdata[13] = 0.0;  // post-hit cooldown timer
    d->userdata[14] = 0.0;  // startup balance-ready timer
    d->userdata[15] = 0.0;  // navigation_enabled flag (0 = pure TrackbikeDyMA balance)
  }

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

  // Read lean command from virtual actuator (ctrlrange [-1, 1] -> [-25, 25] deg)
  constexpr double kMaxLeanDeg = 25.0;
  int lean_act_id = mj_name2id(model, mjOBJ_ACTUATOR, "lean_command");
  double lean_deg = (lean_act_id >= 0) ? (d->ctrl[lean_act_id] * kMaxLeanDeg)
                                       : parameters[6];
  const double upper_lean_rad = lean_deg * kPi / 180.0;

  double QuatRot[4] = {1.0, 0.0, 0.0, 0.0};
  double body_mposM[3] = {0.0, 0.0, 0.0};
  ComputeBikeForwardYawQuat(model, d, parameters[2] * kPi / 180.0, QuatRot);

  for (int i = 0; i < kNumHumanoidMocap; i++) {
    body_mposM[0] = d->mocap_pos[i * 3 + 0];
    body_mposM[1] = d->mocap_pos[i * 3 + 1];
    body_mposM[2] = d->mocap_pos[i * 3 + 2];

    if (IsUpperBodyLeanPart(BodyName(i))) {
      ApplyUpperBodyLean(body_mposM, upper_lean_rad);
    }

    mju_rotVecQuat(body_mposM, body_mposM, QuatRot);

    d->mocap_pos[i * 3 + 0] = body_mposM[0] + d->userdata[0];
    d->mocap_pos[i * 3 + 1] = body_mposM[1] + d->userdata[1];
    d->mocap_pos[i * 3 + 2] = body_mposM[2];
  }

  // ----- Target hit detection, random respawn & State Machine ----- //
  int target_body_id = mj_name2id(model, mjOBJ_BODY, "target");
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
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
      std::uniform_real_distribution<double> world_angle_dist(-kPi, kPi);

constexpr double kMinSpawnRadius = 1.5;
      double r_min_sq = kMinSpawnRadius * kMinSpawnRadius;
      double r_max_sq = max_spawn_dist * max_spawn_dist;
      double rand_dist =
          std::sqrt(r_min_sq + unit_dist(rng) * (r_max_sq - r_min_sq));

      // Compute current bike heading and spawn opposite (behind) with small jitter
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

    // TrackbikeDyMA sign convention: world_y[2] = sin(roll),
    // bike_roll_vel = dot(ang_vel_world, world_x)
    const double* bike_quat = d->xquat + 4 * bike_id;
    const double* ang_vel_world = d->cvel + 6 * bike_id;
    const double* lin_vel_world = d->cvel + 6 * bike_id + 3;

    const double local_x[3] = {1.0, 0.0, 0.0};
    const double local_y[3] = {0.0, 1.0, 0.0};
    double world_x[3], world_y[3];
    mju_rotVecQuat(world_x, local_x, bike_quat);
    mju_rotVecQuat(world_y, local_y, bike_quat);

    double horiz_len = std::max(1e-4, std::hypot(world_x[0], world_x[1]));
    double yaw = std::atan2(world_x[1], world_x[0]);
    double bearing_err = WrapAngle(std::atan2(dy, dx) - yaw);
    double abs_bearing = std::abs(bearing_err);

    double actual_fwd_vel = std::max(0.0, mju_dot3(lin_vel_world, world_x));
    double bike_roll = std::atan2(world_y[2], std::max(0.1, horiz_len));
    double bike_roll_vel = mju_dot3(ang_vel_world, world_x);

    // ---- 1. Startup Balance Gate (pure TrackbikeDyMA until stable) ---- //
    const double kSafeRollRad = 8.0 * kPi / 180.0;
    const double kSafeRollVel = 0.50;
    const double kMinStableVel = 0.80;
    const double kBalanceReadyTime = 1.0;  // hold balanced for 1.0s before steering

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

    // ---- 2. Speed & steering parameters ---- //
    const double kAlignThreshRad = 20.0 * kPi / 180.0;     // 20 deg: aligned
    const double kOppositeThreshRad = 90.0 * kPi / 180.0;  // 90 deg: opposite side
    constexpr double kSlowdownDist = 2.0;
    constexpr double kMaxSteerDeg = 55.0;                  // 50+ deg steering when turning
    constexpr double kTurnVel = 2.5;                       // 0.5 m/s during turns
    constexpr double kAlignedMaxVel = 7.0;                 // 2.0 m/s max when aligned
    constexpr double kStartupBalanceVel = 2.0;             // TrackbikeDyMA startup speed

    double turn_sign = (bearing_err >= 0.0) ? 1.0 : -1.0;
    if (abs_bearing > 2.88) {
      turn_sign = 1.0;
    }

    double goal_lean_deg = 0.0;
    double goal_vel = kStartupBalanceVel;
    double goal_steer_deg = 0.0;

    if (!balanced_for_steering || std::abs(bike_roll) > (15.0 * kPi / 180.0)) {
      // STATE 0: PURE BALANCE (identical to TrackbikeDyMA)
      goal_vel = kStartupBalanceVel;
      goal_lean_deg = 0.0;
      goal_steer_deg = 0.0;
    } else if (d->userdata[13] > 0.01 && abs_bearing > kAlignThreshRad) {
      // STATE 1: POST-HIT COOLDOWN — slow to 0.5 m/s and settle
      goal_vel = kTurnVel;
      goal_lean_deg = 0.0;
      goal_steer_deg = turn_sign * kMaxSteerDeg * 0.7;
    } else if (abs_bearing > kOppositeThreshRad) {
      // STATE 2: OPPOSITE SIDE — 0.5 m/s and 55 deg steering to rotate safely
      goal_vel = kTurnVel;
      goal_lean_deg = 0.0;
      goal_steer_deg = turn_sign * kMaxSteerDeg;
    } else if (abs_bearing > kAlignThreshRad) {
      // STATE 3: ROTATE — ramp smoothly from 0.5 m/s up toward 2.0 m/s as aligned
      double turn_ratio =
          std::clamp((abs_bearing - kAlignThreshRad) /
                         (kOppositeThreshRad - kAlignThreshRad),
                     0.0, 1.0);
      double align_progress = 1.0 - turn_ratio;
      goal_vel = kTurnVel + (kAlignedMaxVel - kTurnVel) * align_progress;
      goal_lean_deg = 0.0;
      goal_steer_deg = turn_sign * kMaxSteerDeg * (0.4 + 0.6 * turn_ratio);
    } else if (front_dist < kSlowdownDist) {
      // STATE 4: CLOSE TO TARGET — slow down gently before reaching waypoint
      double dist_ratio =
          std::clamp((front_dist - 0.8) / (kSlowdownDist - 0.8), 0.0, 1.0);
      goal_vel = kTurnVel + (kAlignedMaxVel - kTurnVel) * dist_ratio;
      goal_lean_deg = 0.0;
      goal_steer_deg = std::clamp(bearing_err * 180.0 / kPi, -20.0, 20.0);
    } else {
      // STATE 5: ALIGNED STRAIGHT — 2.0 m/s max, upright bike
      goal_vel = kAlignedMaxVel;
      goal_lean_deg = 0.0;
      goal_steer_deg = std::clamp(bearing_err * 180.0 / kPi, -15.0, 15.0);
    }

    // Optional manual BikeLeanAngle offset from task2.xml UI slider
    double manual_lean_offset = (parameters.size() > 9) ? parameters[9] : 0.0;
    goal_lean_deg += manual_lean_offset;

    // Smooth lerping so steering changes never destabilize the bike
    double lean_alpha = 0.12;
    double vel_alpha = (goal_vel < d->userdata[11]) ? 0.18 : 0.10;
    double steer_alpha = (!balanced_for_steering) ? 0.25 : 0.15;

    d->userdata[10] = Lerp(d->userdata[10], goal_lean_deg, lean_alpha);
    d->userdata[11] = Lerp(d->userdata[11], goal_vel, vel_alpha);
    d->userdata[12] = Lerp(d->userdata[12], goal_steer_deg, steer_alpha);
  }

  // Update visual steering target spheres
  double target_steer_rad = d->userdata[12] * kPi / 180.0;
  double target_lhand[3], target_rhand[3];
  ComputeSteerGripTargets(model, d, target_steer_rad, target_lhand,
                          target_rhand);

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