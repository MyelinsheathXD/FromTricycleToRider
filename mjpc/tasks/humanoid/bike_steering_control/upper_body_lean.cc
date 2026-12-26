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

#include "mjpc/tasks/humanoid/bike_steering_control/bike_steering_control.h"

#include <cmath>

namespace mjpc::humanoid::trackbike_dyma_detail {
namespace {

constexpr double kLeanPivot[3] = {-0.180, 0.0, 0.800};

} // namespace

bool IsUpperBodyLeanPart(const std::string &name) {
  return name == "head" || name == "lelbow" || name == "relbow" ||
         name == "lshoulder" || name == "rshoulder";
}

void ApplyUpperBodyLean(double pos[3], double lean_rad) {
  if (std::abs(lean_rad) < 1e-8)
    return;
  const double roll_axis[3] = {1.0, 0.0, 0.0};
  double q_lean[4];
  mju_axisAngle2Quat(q_lean, roll_axis, lean_rad);

  double rel[3], rot[3];
  mju_sub3(rel, pos, kLeanPivot);
  mju_rotVecQuat(rot, rel, q_lean);
  mju_add3(pos, kLeanPivot, rot);
}

} // namespace mjpc::humanoid::trackbike_dyma_detail
