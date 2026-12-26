#ifndef MJPC_TASKS_BICLES1HUMAN_BICLES1HUMAN_H_
#define MJPC_TASKS_BICLES1HUMAN_BICLES1HUMAN_H_

#include <memory>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {

class BiCleS1Human : public Task {
 public:
  std::string Name() const override;
  std::string XmlPath() const override;

  class ResidualFn : public BaseResidualFn {
   public:
    explicit ResidualFn(const BiCleS1Human* task) : BaseResidualFn(task) {}

    // [0..47]       : 16 mocap marker XYZ errors (kept at weight 0.0)
    // [48..49]      : Bicycle tilt X and Y stability
    // [50]          : Bicycle forward speed along local +X
    // [51..53]      : Human CoM alignment & height along bicycle perpendicular up-vector
    // [54..59]      : Torso & pelvis up-vector alignment with bicycle up-vector
    // [60..80]      : 21 humanoid joint angle hold errors vs keyframe
    // [81..81+nu-1] : Actuator control effort
    void Residual(const mjModel* model, const mjData* data,
                  double* residual) const override;

   private:
    friend class BiCleS1Human;
  };

  BiCleS1Human() : residual_(this) {}

  void ResetLocked(const mjModel* model) override;
  void TransitionLocked(mjModel* model, mjData* data) override;
  void ModifyScene(const mjModel* model, const mjData* data,
                   mjvScene* scene) const override;

 protected:
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {
    return std::make_unique<ResidualFn>(residual_);
  }
  ResidualFn* InternalResidual() override { return &residual_; }

 private:
  void ApplyInitialPose(const mjModel* model, mjData* data);
  void LogDebugState(const mjModel* model, const mjData* data,
                     const char* tag) const;

  ResidualFn residual_;

  static constexpr int kNumMocapMarkers = 16;
  static constexpr int kMposDim = kNumMocapMarkers * 3;
  static constexpr int kNumHumanJoints = 21;

  std::vector<int> tracked_body_ids_;
  std::vector<int> human_body_ids_;
  double human_total_mass_ = 0.0;
  double total_system_mass_ = 0.0;

  int bike_root_body_id_ = -1;
  int torso_body_id_ = -1;
  int pelvis_body_id_ = -1;
  int bike_joint_qpos_adr_ = -1;
  int bike_joint_qvel_adr_ = -1;
  int human_joint_qpos_adr_ = -1;
  int human_actuated_qpos_adr_ = -1;

  // Runtime-adjustable grip constraint & frame body IDs
  int right_grip_eq_id_ = -1;
  int left_grip_eq_id_ = -1;
  int grip_right_frame_id_ = -1;
  int grip_left_frame_id_ = -1;
  int right_hand_anchor_id_ = -1;
  int left_hand_anchor_id_ = -1;

  // Track last applied initial spawn values so slider changes snap cleanly
  int last_key_idx_ = -1;
  double last_init_x_ = 1.2;
  double last_init_y_ = 0.0;
  double last_init_yaw_ = 0.0;
  bool needs_initial_pose_ = true;

  // Debug print throttle
  double last_debug_log_time_ = -1.0;
};

}  // namespace mjpc

#endif  // MJPC_TASKS_BICLES1HUMAN_BICLES1HUMAN_H_