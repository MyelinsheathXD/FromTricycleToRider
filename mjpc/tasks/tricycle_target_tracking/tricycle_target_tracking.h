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

#ifndef MJPC_TASKS_TRICYCLE_TARGET_TRACKING_TRICYCLE_TARGET_TRACKING_H_
#define MJPC_TASKS_TRICYCLE_TARGET_TRACKING_TRICYCLE_TARGET_TRACKING_H_

#include <memory>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {
class TricycleTargetTracking : public Task {
 public:
  std::string Name() const override;
  std::string XmlPath() const override;
  std::string XmlPath2() const;

  class ResidualFn : public BaseResidualFn {
   public:
    explicit ResidualFn(const TricycleTargetTracking* task) : BaseResidualFn(task) {}

    // ------- Residuals for TricycleTargetTracking task ------
    //   Number of residuals: 12 (across 8 cost terms)
    //     Residual (0..1): XY displacement toward mocap target (2)
    //     Residual (2): Heading error toward mocap target (1)
    //     Residual (3..4): Forward pursuit velocity & lateral slip (2)
    //     Residual (5..6): Upright chassis & inverted-pendulum CoM balance (2)
    //     Residual (7..8): Pursuit steering feedforward & CoM bias (2)
    //     Residual (9..11): Actuator effort [rear, steer, com_shift] (3)
    // ------------------------------------------
    void Residual(const mjModel* model, const mjData* data,
                  double* residual) const override;
  };

  TricycleTargetTracking() : residual_(this) {}

  // If tricycle is within tolerance of target (or orbits close for too long) ->
  // move target randomly.
  void TransitionLocked(mjModel* model, mjData* data) override;

 protected:
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {
    return std::make_unique<ResidualFn>(this);
  }
  ResidualFn* InternalResidual() override { return &residual_; }

 private:
  ResidualFn residual_;
  mutable double close_orbit_timer_ = 0.0;
  mutable double last_sim_time_ = -1.0;
};

}  // namespace mjpc

#endif  // MJPC_TASKS_TRICYCLEMOVECENTERA_TRICYCLEMOVECENTERA_H_