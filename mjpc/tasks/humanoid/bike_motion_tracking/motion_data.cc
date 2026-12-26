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

#include "mjpc/tasks/humanoid/bike_motion_tracking/bike_motion_tracking.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace mjpc::humanoid::bikedyma_tarbreak_detail {
namespace {

constexpr int kMotionLengths[] = {
    30,  // Bike Stand (default)
    121, // Jump - CMU-CMU-02-02_04
    154, // Kick Spin - CMU-CMU-87-87_01
    115, // Spin Kick - CMU-CMU-88-88_06
    78,  // Cartwheel (1) - CMU-CMU-88-88_07
    145, // Crouch Flip - CMU-CMU-88-88_08
    188, // Cartwheel (2) - CMU-CMU-88-88_09
    260, // Monkey Flip - CMU-CMU-90-90_19
    279, // Dance - CMU-CMU-103-103_08
    39,  // Run - CMU-CMU-108-108_13
    510, // Walk - CMU-CMU-137-137_40
    59,  // Walk1
    14,  // Walk2
    14,  // aaboxwalk
    38,  // swordslice
    30,  // walkfMarathon
    34,  // walkBack
    41,  // walkStLeft
    41,  // walkstRight
    68,  // idle
};

const std::array<std::string, 16> kBodyNames = {
    "pelvis",    "head",      "ltoe",  "rtoe",  "lheel",  "rheel",
    "lknee",     "rknee",     "lhand", "rhand", "lelbow", "relbow",
    "lshoulder", "rshoulder", "lhip",  "rhip",
};

} // namespace

const double kPi = 3.14159265358979323846;
const double kFps = 30.0;

int MotionLength(int id) { return kMotionLengths[id]; }

int MotionStartIndex(int id) {
  int start = 0;
  for (int i = 0; i < id; i++) {
    start += MotionLength(i);
  }
  return start;
}

const std::string &BodyName(int index) { return kBodyNames[index]; }

std::tuple<int, int, double, double> ComputeInterpolationValues(double index,
                                                                int max_index) {
  int index_0 =
      std::floor(std::clamp(index, 0.0, static_cast<double>(max_index)));
  int index_1 = std::min(index_0 + 1, max_index);

  double weight_1 =
      std::clamp(index, 0.0, static_cast<double>(max_index)) - index_0;
  double weight_0 = 1.0 - weight_1;

  return {index_0, index_1, weight_0, weight_1};
}

} // namespace mjpc::humanoid::bikedyma_tarbreak_detail