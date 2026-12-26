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

#include "mjpc/tasks/tasks.h"

#include <memory>
#include <vector>

#include "mjpc/task.h"
#include "mjpc/tasks/bicycle_balance/bicycle_balance.h"
#include "mjpc/tasks/bicycle_target_tracking/bicycle_target_tracking.h"
#include "mjpc/tasks/tricycle_target_tracking/tricycle_target_tracking.h"
#include "mjpc/tasks/humanoid/bike_target_tracking/bike_target_tracking.h"
#include "mjpc/tasks/humanoid/bike_steering_control/bike_steering_control.h"
#include "mjpc/tasks/humanoid/motion_tracking/motion_tracking.h"

namespace mjpc {

std::vector<std::shared_ptr<Task>> GetTasks() {
  return {
      std::make_shared<humanoid::HumanoidBikeTargetTracking>(),
      std::make_shared<humanoid::HumanoidBikeSteeringControl>(),
      std::make_shared<humanoid::HumanoidMotionTracking>(),
      std::make_shared<BicycleTargetTracking>(),
      std::make_shared<BicycleBalance>(),
      std::make_shared<TricycleTargetTracking>(),
  };
}
}  // namespace mjpc
