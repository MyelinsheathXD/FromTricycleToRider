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

#ifndef MJPC_TASKS_HUMANOID_BIKE_TARGET_TRACKING_BIKE_TARGET_TRACKING_H_
#define MJPC_TASKS_HUMANOID_BIKE_TARGET_TRACKING_BIKE_TARGET_TRACKING_H_

#include <memory>
#include <string>
#include <tuple>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {
namespace humanoid {

class HumanoidBikeTargetTracking : public Task {
 public:
  class ResidualFn2 : public mjpc::BaseResidualFn {
   public:
    explicit ResidualFn2(const HumanoidBikeTargetTracking* task, int current_mode = 0,
                         double reference_time = 0)
        : mjpc::BaseResidualFn(task),
          current_mode_(current_mode),
          reference_time_(reference_time) {}

    // ------------- Residuals for humanoid bike target task -------------
    void Residual(const mjModel* model, const mjData* data,
                  double* residual) const override;
   private:
    friend class HumanoidBikeTargetTracking;
    int current_mode_;
    double reference_time_;

    int prevkeyframe = 0;
    double pelvisPosSensor[3] = {0, 0, 0};
    double delX = 0.0;
    double delY = 0.0;
    double delZ = 0.0;
  };

  HumanoidBikeTargetTracking() : residual_(this) {}

  void TransitionLocked(mjModel* model, mjData* data) override;

  std::string Name() const override;
  std::string XmlPath() const override;

 protected:
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {
    return std::make_unique<ResidualFn2>(this, residual_.current_mode_,
                                         residual_.reference_time_);
  }
  ResidualFn2* InternalResidual() override { return &residual_; }

 private:
  ResidualFn2 residual_;
  int waypoint_index_ = 0;
  double last_log_time_ = -1.0;
};

}  // namespace humanoid
}  // namespace mjpc

namespace mjpc::humanoid::bikedyma_tarbreak_detail {

extern const double kPi;
extern const double kFps;

int MotionLength(int id);
int MotionStartIndex(int id);
const std::string& BodyName(int index);
std::tuple<int, int, double, double> ComputeInterpolationValues(double index,
                                                                int max_index);

bool IsUpperBodyLeanPart(const std::string& name);
void ApplyUpperBodyLean(double pos[3], double roll_lean_rad,
                        double pitch_lean_rad);
void ComputeBikeForwardYawQuat(const mjModel* model, const mjData* data,
                               double fallback_yaw_rad, double q_out[4]);
void ComputeSteerGripTargets(const mjModel* model, const mjData* data,
                             double steer_angle_rad, double target_lhand[3],
                             double target_rhand[3]);

}  // namespace mjpc::humanoid::bikedyma_tarbreak_detail

#endif  // MJPC_TASKS_HUMANOID_BIKEDYMATARBREAK_TASK_H_