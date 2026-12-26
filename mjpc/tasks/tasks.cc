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
// #include "mjpc/tasks/acrobot/acrobot.h"
// #include "mjpc/tasks/allegro/allegro.h"
// #include "mjpc/tasks/bimanual/handover/handover.h"
// #include "mjpc/tasks/bimanual/insert/insert.h"
// #include "mjpc/tasks/bimanual/reorient/reorient.h"
// #include "mjpc/tasks/cartpole/cartpole.h"
// #include "mjpc/tasks/fingers/fingers.h"
// #include "mjpc/tasks/humanoid/interact/interact.h"
// #include "mjpc/tasks/humanoid/stand/stand.h"
// #include "mjpc/tasks/humanoid/tracking/tracking.h"
// #include "mjpc/tasks/humanoid/walk/walk.h"
// #include "mjpc/tasks/manipulation/manipulation.h"
// DEEPMIND INTERNAL IMPORT
#include "mjpc/tasks/op3/stand.h"
// #include "mjpc/tasks/panda/panda.h"
// #include "mjpc/tasks/particle/particle.h"
 #include "mjpc/tasks/quadrotor/quadrotor.h"
// #include "mjpc/tasks/quadruped/quadruped.h"
#include "mjpc/tasks/rubik/solve.h"
#include "mjpc/tasks/shadow_reorient/hand.h"
// #include "mjpc/tasks/swimmer/swimmer.h"
// #include "mjpc/tasks/walker/walker.h"
#include "mjpc/tasks/TriCycleMoveCenterA/TriCycleMoveCenterA.h"
// #include "mjpc/tasks/BiCycleMoveCenterA/BiCycleMoveCenterA.h"
// #include "mjpc/tasks/BiCycleStable/BiCycleStable.h"
#include "mjpc/tasks/BiCycleStable1/BiCycleStable1.h"
// #include "mjpc/tasks/BiCycleStable1Target/BiCycleStable1Target.h"
#include "mjpc/tasks/BiCycleStable1Target1/BiCycleStable1Target1.h"
// #include "mjpc/tasks/BiCleS1Human/BiCleS1Human.h"
// #include "mjpc/tasks/HumanBikeBalance/HumanBikeBalance.h"
// #include "mjpc/tasks/HumanBikeBalanceTarget/HumanBikeBalanceTarget.h"
// #include "mjpc/tasks/HumanBikeBalanceStatic/HumanBikeBalanceStatic.h"
// #include "mjpc/tasks/HumanBikeBalanceStaticMin/HumanBikeBalanceStaticMin.h"
// #include "mjpc/tasks/HumanBikeBalanceDynamic/HumanBikeBalanceDynamic.h"
#include "mjpc/tasks/humanoid/tracking2/tracking2.h"
// #include "mjpc/tasks/humanoid/trackingbike/trackingbike.h"
// #include "mjpc/tasks/humanoid/trackingbikeDy/trackingbikeDy.h"
// #include "mjpc/tasks/humanoid/trackbikeDyM/trackbikeDyM.h"
#include "mjpc/tasks/humanoid/trackbikeDyMA/trackbikeDyMA.h"
// #include "mjpc/tasks/humanoid/bikeDyMATar/bikeDyMATar.h"
#include "mjpc/tasks/humanoid/bikeDyMATarBreak/bikeDyMATarBreak.h"

namespace mjpc {

std::vector<std::shared_ptr<Task>> GetTasks() {
  return {
      std::make_shared<humanoid::BikeDyMATarBreak>(),
      // std::make_shared<humanoid::BikeDyMATar>(),
      std::make_shared<humanoid::TrackbikeDyMA>(),
      //std::make_shared<humanoid::TrackbikeDyM>(),
      // std::make_shared<humanoid::TrackingbikeDy>(),
      // std::make_shared<humanoid::Trackingbike>(),
      std::make_shared<humanoid::Tracking2>(),
      // std::make_shared<HumanBikeBalanceDynamic>(),
      // std::make_shared<HumanBikeBalanceStaticMin>(),
      // std::make_shared<HumanBikeBalanceStatic>(),
      // std::make_shared<HumanBikeBalanceTarget>(),
      //std::make_shared<HumanBikeBalance>(),
      //std::make_shared<BiCleS1Human>(),
      std::make_shared<BiCycleStable1Target1>(),
      //std::make_shared<BiCycleStable1Target>(),
      std::make_shared<BiCycleStable1>(),
      //std::make_shared<BiCycleStable>(),
      // std::make_shared<Acrobot>(),
      // std::make_shared<Allegro>(),
      //std::make_shared<aloha::Handover>(),
      //std::make_shared<aloha::Insert>(),
      //std::make_shared<aloha::Reorient>(),
      // std::make_shared<Cartpole>(),
      // std::make_shared<Fingers>(),
      // std::make_shared<humanoid::Interact>(),
      // std::make_shared<humanoid::Stand>(),
      // std::make_shared<humanoid::Tracking>(),
      // std::make_shared<humanoid::Walk>(),
      // std::make_shared<manipulation::Bring>(),
      // DEEPMIND INTERNAL TASKS
      // std::make_shared<OP3>(),
      // std::make_shared<Panda>(),
      // std::make_shared<Particle>(),
      // std::make_shared<ParticleFixed>(),
      // std::make_shared<Rubik>(),
      // std::make_shared<ShadowReorient>(),
      // std::make_shared<Quadrotor>(),
      // std::make_shared<QuadrupedFlat>(),
      // std::make_shared<QuadrupedHill>(),
      // std::make_shared<Swimmer>(),
      // std::make_shared<Walker>(),
        std::make_shared<TriCycleMoveCenterA>(),
      //std::make_shared<BiCycleMoveCenterA>(),
};
}
}  // namespace mjpc