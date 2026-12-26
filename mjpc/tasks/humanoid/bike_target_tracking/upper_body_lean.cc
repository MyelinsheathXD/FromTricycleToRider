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

#include <cmath>

namespace mjpc::humanoid::bikedyma_tarbreak_detail {
namespace {

constexpr double kLeanPivot[3] = {-0.180, 0.0, 0.800};

} // namespace

bool IsUpperBodyLeanPart(const std::string &name) {
  return name == "head" || name == "lelbow" || name == "relbow" ||
         name == "lshoulder" || name == "rshoulder";
}

void ApplyUpperBodyLean(double pos[3], double roll_lean_rad,
                        double pitch_lean_rad) {
  if (std::abs(roll_lean_rad) < 1e-8 && std::abs(pitch_lean_rad) < 1e-8)
    return;

  double rel[3], rot[3];
  mju_sub3(rel, pos, kLeanPivot);

  // Forward/backward pitch around Y-axis (+angle leans forward)
  if (std::abs(pitch_lean_rad) >= 1e-8) {
    const double pitch_axis[3] = {0.0, 1.0, 0.0};
    double q_pitch[4];
    mju_axisAngle2Quat(q_pitch, pitch_axis, pitch_lean_rad);
    mju_rotVecQuat(rot, rel, q_pitch);
    mju_copy3(rel, rot);
  }

  // Left/right roll around X-axis
  if (std::abs(roll_lean_rad) >= 1e-8) {
    const double roll_axis[3] = {1.0, 0.0, 0.0};
    double q_roll[4];
    mju_axisAngle2Quat(q_roll, roll_axis, roll_lean_rad);
    mju_rotVecQuat(rot, rel, q_roll);
    mju_copy3(rel, rot);
  }

  mju_add3(pos, kLeanPivot, rel);
}

} // namespace mjpc::humanoid::bikedyma_tarbreak_detail