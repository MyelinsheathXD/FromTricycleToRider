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

#ifndef MJPC_TASKS_HUMANBIKEBALANCEDYNAMIC_HUMANBIKEBALANCEDYNAMIC_H_
#define MJPC_TASKS_HUMANBIKEBALANCEDYNAMIC_HUMANBIKEBALANCEDYNAMIC_H_

#include <memory>
#include <random>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {
class HumanBikeBalanceDynamic : public Task {
 public:
  std::string Name() const override;
  std::string XmlPath() const override;

  void TransitionLocked(mjModel* model, mjData* data) override;

  class ResidualFn : public BaseResidualFn {
   public:
    explicit ResidualFn(const HumanBikeBalanceDynamic* task)
        : BaseResidualFn(task) {}

    void Residual(const mjModel* model, const mjData* data,
                  double* residual) const override;
  };

  HumanBikeBalanceDynamic() : residual_(this) {}

 protected:
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {
    return std::make_unique<ResidualFn>(this);
  }
  ResidualFn* InternalResidual() override { return &residual_; }

 private:
  ResidualFn residual_;
  double last_target_x_ = 8.0;
  double last_target_y_ = 0.0;

  // Random target spawning
  std::mt19937 rng_{std::random_device{}()};  // use a fixed seed for repeatable runs
  double last_time_ = 0.0;
  double next_change_time_ = 15.0;  // forced relocation deadline [s]
};

}  // namespace mjpc

#endif  // MJPC_TASKS_HUMANBIKEBALANCEDYNAMIC_HUMANBIKEBALANCEDYNAMIC_H_