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

#ifndef MJPC_TASKS_BICYCLESTABLE_BICYCLESTABLE_H_
#define MJPC_TASKS_BICYCLESTABLE_BICYCLESTABLE_H_

#include <memory>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {
class BiCycleStable : public Task {
 public:
  std::string Name() const override;
  std::string XmlPath() const override;
  std::string XmlPath2() const;

  class ResidualFn : public BaseResidualFn {
   public:
    explicit ResidualFn(const BiCycleStable* task)
        : BaseResidualFn(task), task_(task) {}

    void Residual(const mjModel* model, const mjData* data,
                  double* residual) const override;

   private:
    const BiCycleStable* task_;
  };

  BiCycleStable() : residual_(this) {}

  void TransitionLocked(mjModel* model, mjData* data) override;

 protected:
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {
    return std::make_unique<ResidualFn>(this);
  }
  ResidualFn* InternalResidual() override { return &residual_; }

 private:
  friend class ResidualFn;
  ResidualFn residual_;
  bool initialized_ = false;
  double last_time_ = -1.0;
  double anchor_x_ = 1.2;
  double anchor_y_ = 0.0;
  double anchor_yaw_ = 0.0;
};

}  // namespace mjpc

#endif  // MJPC_TASKS_BICYCLESTABLE_BICYCLESTABLE_H_