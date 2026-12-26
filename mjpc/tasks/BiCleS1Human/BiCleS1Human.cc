#include "mjpc/tasks/BiCleS1Human/BiCleS1Human.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>
#include "mjpc/utilities.h"

namespace mjpc {

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

// Transform a point expressed in bicycle_0's local frame into world coordinates
void BikeLocalToWorld(const mjData* data, int bike_body_id,
                      const mjtNum local_pos[3], mjtNum world_pos[3]) {
  if (bike_body_id >= 0) {
    const mjtNum* bike_pos = data->xpos + 3 * bike_body_id;
    const mjtNum* bike_mat = data->xmat + 9 * bike_body_id;
    mju_mulMatVec3(world_pos, bike_mat, local_pos);
    mju_addTo3(world_pos, bike_pos);
  } else {
    mju_copy3(world_pos, local_pos);
  }
}

// Transform a world point into bicycle_0's local frame
void WorldToBikeLocal(const mjData* data, int bike_body_id,
                      const mjtNum world_pos[3], mjtNum local_pos[3]) {
  if (bike_body_id >= 0) {
    const mjtNum* bike_pos = data->xpos + 3 * bike_body_id;
    const mjtNum* bike_mat = data->xmat + 9 * bike_body_id;
    mjtNum rel[3];
    mju_sub3(rel, world_pos, bike_pos);
    local_pos[0] = bike_mat[0] * rel[0] + bike_mat[3] * rel[1] + bike_mat[6] * rel[2];
    local_pos[1] = bike_mat[1] * rel[0] + bike_mat[4] * rel[1] + bike_mat[7] * rel[2];
    local_pos[2] = bike_mat[2] * rel[0] + bike_mat[5] * rel[1] + bike_mat[8] * rel[2];
  } else {
    mju_copy3(local_pos, world_pos);
  }
}

// Extract roll, pitch, yaw (in degrees) from a 3x3 row-major rotation matrix
void MatToRPYDeg(const mjtNum* m, double* roll_deg, double* pitch_deg,
                 double* yaw_deg) {
  double sinp = -m[6];
  double pitch = (std::abs(sinp) >= 1.0)
                     ? std::copysign(3.14159265358979323846 / 2.0, sinp)
                     : std::asin(sinp);
  double roll = std::atan2(m[7], m[8]);
  double yaw = std::atan2(m[3], m[0]);
  *roll_deg = roll * kRadToDeg;
  *pitch_deg = pitch * kRadToDeg;
  *yaw_deg = yaw * kRadToDeg;
}

}  // namespace

std::string BiCleS1Human::Name() const { return "BiCleS1Human"; }

std::string BiCleS1Human::XmlPath() const {
  return GetModelPath("BiCleS1Human/task.xml");
}

void BiCleS1Human::LogDebugState(const mjModel* model, const mjData* data,
                                 const char* tag) const {
  int key_idx = 0;
  if (model->nkey > 0 && !residual_.parameters_.empty()) {
    key_idx = std::clamp(static_cast<int>(std::round(residual_.parameters_[0])),
                         0, model->nkey - 1);
  }
  double target_lon =
      (residual_.parameters_.size() >= 11) ? residual_.parameters_[10] : -0.04;
  double target_up =
      (residual_.parameters_.size() >= 12) ? residual_.parameters_[11] : 0.50;

  std::printf(
      "\n================ [%s] t=%.4fs | key=%d | nefc=%d | niter=%d ================\n",
      tag, data->time, key_idx, data->nefc, data->solver_niter[0]);

  // 1. Bicycle state
  if (bike_root_body_id_ >= 0) {
    const mjtNum* bpos = data->xpos + 3 * bike_root_body_id_;
    const mjtNum* bmat = data->xmat + 9 * bike_root_body_id_;
    double r_deg = 0.0, p_deg = 0.0, y_deg = 0.0;
    MatToRPYDeg(bmat, &r_deg, &p_deg, &y_deg);

    std::printf(
        "  BIKE_POS   : [%.3f, %.3f, %.3f] | RPY(deg)=[roll=%.2f, pitch=%.2f, yaw=%.2f] | up_xy=[%.3f, %.3f]\n",
        bpos[0], bpos[1], bpos[2], r_deg, p_deg, y_deg, bmat[2], bmat[5]);

    if (bike_joint_qvel_adr_ >= 0 && bike_joint_qvel_adr_ + 6 <= model->nv) {
      const mjtNum* bv = data->qvel + bike_joint_qvel_adr_;
      std::printf(
          "  BIKE_VEL   : lin=[%.3f, %.3f, %.3f] m/s | ang=[%.3f, %.3f, %.3f] rad/s\n",
          bv[0], bv[1], bv[2], bv[3], bv[4], bv[5]);
    }
  }

  // 2. Human-only CoM and Full-System CoM in Bike Local Frame
  if (bike_root_body_id_ >= 0 && human_total_mass_ > 1e-6) {
    mjtNum human_com[3] = {0.0, 0.0, 0.0};
    for (int body_id : human_body_ids_) {
      mju_addToScl3(human_com, data->xipos + 3 * body_id,
                    model->body_mass[body_id] / human_total_mass_);
    }
    mjtNum hcom_local[3];
    WorldToBikeLocal(data, bike_root_body_id_, human_com, hcom_local);

    mjtNum sys_com[3] = {0.0, 0.0, 0.0};
    if (total_system_mass_ > 1e-6) {
      for (int b = 1; b < model->nbody; ++b) {
        mju_addToScl3(sys_com, data->xipos + 3 * b,
                      model->body_mass[b] / total_system_mass_);
      }
    }
    mjtNum scom_local[3];
    WorldToBikeLocal(data, bike_root_body_id_, sys_com, scom_local);

    std::printf(
        "  HUMAN_COM  : local=[lon=%.3f (tgt=%.3f, err=%+.3f), lat=%+.3f, up=%.3f (tgt=%.3f, err=%+.3f)]\n",
        hcom_local[0], target_lon, hcom_local[0] - target_lon, hcom_local[1],
        hcom_local[2], target_up, hcom_local[2] - target_up);
    std::printf(
        "  SYSTEM_COM : local=[lon=%.3f, lat=%+.3f, up=%.3f] (rear_axle=-0.314, front_contact=+0.550)\n",
        scom_local[0], scom_local[1], scom_local[2]);
  }

  // 3. Torso & Pelvis local positions + pitch
  if (torso_body_id_ >= 0 && pelvis_body_id_ >= 0) {
    mjtNum torso_loc[3], pelvis_loc[3];
    WorldToBikeLocal(data, bike_root_body_id_, data->xpos + 3 * torso_body_id_,
                     torso_loc);
    WorldToBikeLocal(data, bike_root_body_id_, data->xpos + 3 * pelvis_body_id_,
                     pelvis_loc);

    double tr = 0.0, tp = 0.0, ty = 0.0;
    double pr = 0.0, pp = 0.0, py = 0.0;
    MatToRPYDeg(data->xmat + 9 * torso_body_id_, &tr, &tp, &ty);
    MatToRPYDeg(data->xmat + 9 * pelvis_body_id_, &pr, &pp, &py);

    std::printf(
        "  TORSO_LOC  : [%.3f, %.3f, %.3f] pitch=%.2f deg | PELVIS_LOC: [%.3f, %.3f, %.3f] pitch=%.2f deg\n",
        torso_loc[0], torso_loc[1], torso_loc[2], tp, pelvis_loc[0],
        pelvis_loc[1], pelvis_loc[2], pp);
  }

  // 4. Key leg/arm joint angles (current vs target keyframe)
  if (model->nkey > 0 && human_actuated_qpos_adr_ >= 0) {
    const mjtNum* kq = model->key_qpos + key_idx * model->nq;
    int a = human_actuated_qpos_adr_;
    std::printf(
        "  JOINTS_R   : abd_y=%.2f(%.2f) | hip_y=%.2f(%.2f) | knee=%.2f(%.2f) | ank_y=%.2f(%.2f) | sh1=%.2f(%.2f) | elb=%.2f(%.2f)\n",
        data->qpos[a + 1], kq[a + 1], data->qpos[a + 5], kq[a + 5],
        data->qpos[a + 6], kq[a + 6], data->qpos[a + 7], kq[a + 7],
        data->qpos[a + 15], kq[a + 15], data->qpos[a + 17], kq[a + 17]);
  }

  // 5. Equality constraint errors
  const char* frame_pairs[4][3] = {
      {"R_hand_grip",  "grip_right_frame",  "hand_right_anchor"},
      {"L_hand_grip",  "grip_left_frame",   "hand_left_anchor"},
      {"R_foot_pedal", "pedal_right_frame", "foot_right_anchor"},
      {"L_foot_pedal", "pedal_left_frame",  "foot_left_anchor"},
  };
  std::printf("  CONSTRAINTS:");
  for (int i = 0; i < 4; ++i) {
    int b1 = mj_name2id(model, mjOBJ_BODY, frame_pairs[i][1]);
    int b2 = mj_name2id(model, mjOBJ_BODY, frame_pairs[i][2]);
    if (b1 >= 0 && b2 >= 0) {
      mjtNum diff[3];
      mju_sub3(diff, data->xpos + 3 * b2, data->xpos + 3 * b1);
      std::printf(" %s=%.4fm", frame_pairs[i][0], mju_norm3(diff));
    }
  }
  std::printf("\n");

  // 6. Controls
  if (model->nu >= 24) {
    double max_human_ctrl = 0.0;
    for (int i = 3; i < model->nu; ++i) {
      max_human_ctrl = std::max(max_human_ctrl, std::abs(data->ctrl[i]));
    }
    std::printf(
        "  CTRL       : rear_drive=%+.3f | steer=%+.3f | com_shift=%+.3f | max_human_ctrl=%.3f\n",
        data->ctrl[0], data->ctrl[1], data->ctrl[2], max_human_ctrl);
  }
  std::fflush(stdout);
}

void BiCleS1Human::ResidualFn::Residual(const mjModel* model,
                                        const mjData* data,
                                        double* residual) const {
  int counter = 0;

  int key_idx = 0;
  if (model->nkey > 0 && !parameters_.empty()) {
    key_idx = std::clamp(static_cast<int>(std::round(parameters_[0])), 0,
                         model->nkey - 1);
  }

  const BiCleS1Human* task = static_cast<const BiCleS1Human*>(task_);

  // 1. Keyframe Pose Tracking Residual (16 markers x 3 XYZ = 48 dims, weight = 0.0 in task.xml)
  if (model->nkey > 0 && model->nmocap >= kNumMocapMarkers &&
      static_cast<int>(task->tracked_body_ids_.size()) == kNumMocapMarkers) {
    const mjtNum* key_mpos = model->key_mpos + key_idx * (3 * model->nmocap);

    for (int i = 0; i < kNumMocapMarkers; ++i) {
      int body_id = task->tracked_body_ids_[i];
      if (body_id >= 0) {
        mjtNum target_world[3];
        BikeLocalToWorld(data, task->bike_root_body_id_, key_mpos + 3 * i,
                         target_world);

        residual[counter++] = data->xpos[3 * body_id + 0] - target_world[0];
        residual[counter++] = data->xpos[3 * body_id + 1] - target_world[1];
        residual[counter++] = data->xpos[3 * body_id + 2] - target_world[2];
      } else {
        residual[counter++] = 0.0;
        residual[counter++] = 0.0;
        residual[counter++] = 0.0;
      }
    }
  } else {
    for (int i = 0; i < kMposDim; ++i) {
      residual[counter++] = 0.0;
    }
  }

  // 2. Bicycle Upright Balance Residual (2 dims: up-vector tilt X & Y)
  if (task->bike_root_body_id_ >= 0) {
    const mjtNum* xmat = data->xmat + 9 * task->bike_root_body_id_;
    residual[counter++] = xmat[2];  // Tilt X (forward/backward pitch)
    residual[counter++] = xmat[5];  // Tilt Y (lateral roll)
  } else {
    residual[counter++] = 0.0;
    residual[counter++] = 0.0;
  }

  // 3. Human CoM Alignment & Elevation along Bicycle Perpendicular Up-Vector (3 dims)
  if (task->bike_root_body_id_ >= 0 && task->human_total_mass_ > 1e-6) {
    mjtNum human_com[3] = {0.0, 0.0, 0.0};
    for (int body_id : task->human_body_ids_) {
      mjtNum mass = model->body_mass[body_id];
      const mjtNum* xipos = data->xipos + 3 * body_id;
      human_com[0] += mass * xipos[0];
      human_com[1] += mass * xipos[1];
      human_com[2] += mass * xipos[2];
    }
    mju_scl3(human_com, human_com, 1.0 / task->human_total_mass_);

    const mjtNum* bike_pos = data->xpos + 3 * task->bike_root_body_id_;
    const mjtNum* bike_mat = data->xmat + 9 * task->bike_root_body_id_;
    mjtNum rel_world[3];
    mju_sub3(rel_world, human_com, bike_pos);

    double com_lon = bike_mat[0] * rel_world[0] + bike_mat[3] * rel_world[1] +
                     bike_mat[6] * rel_world[2];
    double com_lat = bike_mat[1] * rel_world[0] + bike_mat[4] * rel_world[1] +
                     bike_mat[7] * rel_world[2];
    double com_up  = bike_mat[2] * rel_world[0] + bike_mat[5] * rel_world[1] +
                     bike_mat[8] * rel_world[2];

    double target_lon = (parameters_.size() >= 11) ? parameters_[10] : -0.04;
    double target_up  = (parameters_.size() >= 12) ? parameters_[11] : 0.50;

    residual[counter++] = com_lat;               // Lateral offset from bike up-plane
    residual[counter++] = com_lon - target_lon;  // Fore-aft offset along bike frame
    residual[counter++] = com_up - target_up;    // Height along bike perpendicular up-vector
  } else {
    residual[counter++] = 0.0;
    residual[counter++] = 0.0;
    residual[counter++] = 0.0;
  }

  // 4. Torso & Pelvis Up-Vector Alignment with Bicycle Up-Vector (6 dims)
  if (task->bike_root_body_id_ >= 0 && task->torso_body_id_ >= 0 &&
      task->pelvis_body_id_ >= 0) {
    const mjtNum* bike_mat   = data->xmat + 9 * task->bike_root_body_id_;
    const mjtNum* torso_mat  = data->xmat + 9 * task->torso_body_id_;
    const mjtNum* pelvis_mat = data->xmat + 9 * task->pelvis_body_id_;

    residual[counter++] = torso_mat[2] - bike_mat[2];
    residual[counter++] = torso_mat[5] - bike_mat[5];
    residual[counter++] = torso_mat[8] - bike_mat[8];

    residual[counter++] = pelvis_mat[2] - bike_mat[2];
    residual[counter++] = pelvis_mat[5] - bike_mat[5];
    residual[counter++] = pelvis_mat[8] - bike_mat[8];
  } else {
    for (int i = 0; i < 6; ++i) {
      residual[counter++] = 0.0;
    }
  }

  // 5. Stationary Extended Joint Posture Hold (21 dims: joint angle error vs keyframe)
  if (model->nkey > 0 && task->human_actuated_qpos_adr_ >= 0 &&
      task->human_actuated_qpos_adr_ + kNumHumanJoints <= model->nq) {
    const mjtNum* key_qpos = model->key_qpos + key_idx * model->nq;
    for (int i = 0; i < kNumHumanJoints; ++i) {
      int adr = task->human_actuated_qpos_adr_ + i;
      residual[counter++] = data->qpos[adr] - key_qpos[adr];
    }
  } else {
    for (int i = 0; i < kNumHumanJoints; ++i) {
      residual[counter++] = 0.0;
    }
  }

  // 6. Control Effort Regularization (nu dims: 3 bike + 21 humanoid = 24)
  for (int i = 0; i < model->nu; ++i) {
    residual[counter++] = data->ctrl[i];
  }

  CheckSensorDim(model, counter);
}

void BiCleS1Human::ApplyInitialPose(const mjModel* model, mjData* data) {
  if (model->nkey <= 0) return;

  int key_idx = 0;
  if (!residual_.parameters_.empty()) {
    key_idx = std::clamp(static_cast<int>(std::round(residual_.parameters_[0])),
                         0, model->nkey - 1);
  }

  double init_x =
      (residual_.parameters_.size() >= 8) ? residual_.parameters_[7] : 1.2;
  double init_y =
      (residual_.parameters_.size() >= 9) ? residual_.parameters_[8] : 0.0;
  double init_yaw =
      (residual_.parameters_.size() >= 10) ? residual_.parameters_[9] : 0.0;

  const mjtNum* key_qpos = model->key_qpos + key_idx * model->nq;
  mju_copy(data->qpos, key_qpos, model->nq);
  mju_zero(data->qvel, model->nv);
  mju_zero(data->ctrl, model->nu);

  mjtNum yaw_quat[4] = {std::cos(0.5 * init_yaw), 0.0, 0.0,
                        std::sin(0.5 * init_yaw)};

  if (bike_joint_qpos_adr_ >= 0 && bike_joint_qpos_adr_ + 7 <= model->nq &&
      human_joint_qpos_adr_ >= 0 && human_joint_qpos_adr_ + 7 <= model->nq) {
    // 1. Compute human root pose local to the keyframe's bicycle pose
    mjtNum key_bike_pos[3] = {key_qpos[bike_joint_qpos_adr_ + 0],
                              key_qpos[bike_joint_qpos_adr_ + 1],
                              key_qpos[bike_joint_qpos_adr_ + 2]};
    mjtNum key_bike_quat[4] = {key_qpos[bike_joint_qpos_adr_ + 3],
                               key_qpos[bike_joint_qpos_adr_ + 4],
                               key_qpos[bike_joint_qpos_adr_ + 5],
                               key_qpos[bike_joint_qpos_adr_ + 6]};
    mjtNum key_bike_quat_inv[4];
    mju_negQuat(key_bike_quat_inv, key_bike_quat);

    mjtNum key_human_pos[3] = {key_qpos[human_joint_qpos_adr_ + 0],
                               key_qpos[human_joint_qpos_adr_ + 1],
                               key_qpos[human_joint_qpos_adr_ + 2]};
    mjtNum key_human_quat[4] = {key_qpos[human_joint_qpos_adr_ + 3],
                                key_qpos[human_joint_qpos_adr_ + 4],
                                key_qpos[human_joint_qpos_adr_ + 5],
                                key_qpos[human_joint_qpos_adr_ + 6]};

    mjtNum diff_world[3], local_human_pos[3], local_human_quat[4];
    mju_sub3(diff_world, key_human_pos, key_bike_pos);
    mju_rotVecQuat(local_human_pos, diff_world, key_bike_quat_inv);
    mju_mulQuat(local_human_quat, key_bike_quat_inv, key_human_quat);

    // 2. Place bicycle at target (init_x, init_y, key_z) + init_yaw
    mjtNum new_bike_pos[3] = {init_x, init_y, key_bike_pos[2]};
    mjtNum new_bike_quat[4];
    mju_mulQuat(new_bike_quat, yaw_quat, key_bike_quat);

    mju_copy3(data->qpos + bike_joint_qpos_adr_ + 0, new_bike_pos);
    mju_copy4(data->qpos + bike_joint_qpos_adr_ + 3, new_bike_quat);

    // 3. Reconstruct human world pose from local-to-bike offset
    mjtNum rotated_offset[3], new_human_pos[3], new_human_quat[4];
    mju_rotVecQuat(rotated_offset, local_human_pos, new_bike_quat);
    mju_add3(new_human_pos, new_bike_pos, rotated_offset);
    mju_mulQuat(new_human_quat, new_bike_quat, local_human_quat);

    mju_copy3(data->qpos + human_joint_qpos_adr_ + 0, new_human_pos);
    mju_copy4(data->qpos + human_joint_qpos_adr_ + 3, new_human_quat);
  }

  // Kinematics only (never call mj_step or mutate model->opt inside TransitionLocked)
  mj_kinematics(model, data);

  LogDebugState(model, data, "SPAWN_POSE");
  last_debug_log_time_ = data->time;

  last_key_idx_ = key_idx;
  last_init_x_ = init_x;
  last_init_y_ = init_y;
  last_init_yaw_ = init_yaw;
  needs_initial_pose_ = false;
}

void BiCleS1Human::ResetLocked(const mjModel* model) {
  if (!residual_.parameters_.empty() && model->nkey > 0) {
    residual_.parameters_[0] = std::clamp(
        residual_.parameters_[0], 0.0, static_cast<double>(model->nkey - 1));
  }

  bike_root_body_id_ = mj_name2id(model, mjOBJ_BODY, "bicycle_0");
  if (bike_root_body_id_ < 0) {
    bike_root_body_id_ = mj_name2id(model, mjOBJ_BODY, "bicycle");
  }
  if (bike_root_body_id_ < 0) {
    bike_root_body_id_ = mj_name2id(model, mjOBJ_BODY, "torso");
  }

  torso_body_id_ = mj_name2id(model, mjOBJ_BODY, "torso");
  pelvis_body_id_ = mj_name2id(model, mjOBJ_BODY, "pelvis");

  total_system_mass_ = 0.0;
  for (int b = 1; b < model->nbody; ++b) {
    total_system_mass_ += model->body_mass[b];
  }

  human_body_ids_.clear();
  human_total_mass_ = 0.0;
  if (torso_body_id_ >= 0) {
    for (int b = 1; b < model->nbody; ++b) {
      int curr = b;
      while (curr > 0) {
        if (curr == torso_body_id_) {
          human_body_ids_.push_back(b);
          human_total_mass_ += model->body_mass[b];
          break;
        }
        curr = model->body_parentid[curr];
      }
    }
  }

  int bike_jnt = mj_name2id(model, mjOBJ_JOINT, "joint_1_1");
  bike_joint_qpos_adr_ = (bike_jnt >= 0) ? model->jnt_qposadr[bike_jnt] : -1;
  bike_joint_qvel_adr_ = (bike_jnt >= 0) ? model->jnt_dofadr[bike_jnt] : -1;

  int human_jnt = mj_name2id(model, mjOBJ_JOINT, "root");
  human_joint_qpos_adr_ = (human_jnt >= 0) ? model->jnt_qposadr[human_jnt] : -1;

  int first_human_actuated_jnt = mj_name2id(model, mjOBJ_JOINT, "abdomen_z");
  human_actuated_qpos_adr_ =
      (first_human_actuated_jnt >= 0)
          ? model->jnt_qposadr[first_human_actuated_jnt]
          : -1;

  right_grip_eq_id_ = mj_name2id(model, mjOBJ_EQUALITY, "right_hand_grip");
  left_grip_eq_id_ = mj_name2id(model, mjOBJ_EQUALITY, "left_hand_grip");
  grip_right_frame_id_ = mj_name2id(model, mjOBJ_BODY, "grip_right_frame");
  grip_left_frame_id_ = mj_name2id(model, mjOBJ_BODY, "grip_left_frame");
  right_hand_anchor_id_ = mj_name2id(model, mjOBJ_BODY, "hand_right_anchor");
  left_hand_anchor_id_ = mj_name2id(model, mjOBJ_BODY, "hand_left_anchor");

  static const char* kHumanoidBodyNames[kNumMocapMarkers] = {
      "pelvis",           // 0
      "torso",            // 1
      "head",             // 2
      "upper_arm_right",  // 3
      "lower_arm_right",  // 4
      "hand_right",       // 5
      "upper_arm_left",   // 6
      "lower_arm_left",   // 7
      "hand_left",        // 8
      "thigh_right",      // 9
      "shin_right",       // 10
      "foot_right",       // 11
      "thigh_left",       // 12
      "shin_left",        // 13
      "foot_left",        // 14
      "waist_lower"       // 15
  };

  tracked_body_ids_.resize(kNumMocapMarkers);
  for (int i = 0; i < kNumMocapMarkers; ++i) {
    tracked_body_ids_[i] =
        mj_name2id(model, mjOBJ_BODY, kHumanoidBodyNames[i]);
  }

  last_debug_log_time_ = -1.0;
  needs_initial_pose_ = true;
}

void BiCleS1Human::TransitionLocked(mjModel* model, mjData* data) {
  // 1. Wipe out qpos0-baked anchor1 (0..2) AND anchor2 (3..5) on ALL 4 equality constraints
  const char* eq_names[4] = {"right_hand_grip", "left_hand_grip",
                             "right_foot_pedal", "left_foot_pedal"};
  for (int i = 0; i < 4; ++i) {
    int eq_id = mj_name2id(model, mjOBJ_EQUALITY, eq_names[i]);
    if (eq_id >= 0) {
      for (int k = 0; k < 6; ++k) {
        model->eq_data[eq_id * mjNEQDATA + k] = 0.0;
      }
    }
  }

  // 2. Update both hand attachment frames at runtime from UI sliders
  if (residual_.parameters_.size() >= 7) {
    double grip_x = residual_.parameters_[1];
    double grip_width = residual_.parameters_[2];
    double grip_z = residual_.parameters_[3];
    double hand_off_x = residual_.parameters_[4];
    double hand_off_y = residual_.parameters_[5];
    double hand_off_z = residual_.parameters_[6];

    if (grip_right_frame_id_ >= 0) {
      model->body_pos[grip_right_frame_id_ * 3 + 0] = grip_x;
      model->body_pos[grip_right_frame_id_ * 3 + 1] = -grip_width;
      model->body_pos[grip_right_frame_id_ * 3 + 2] = grip_z;
    }
    if (grip_left_frame_id_ >= 0) {
      model->body_pos[grip_left_frame_id_ * 3 + 0] = grip_x;
      model->body_pos[grip_left_frame_id_ * 3 + 1] = grip_width;
      model->body_pos[grip_left_frame_id_ * 3 + 2] = grip_z;
    }

    if (right_hand_anchor_id_ >= 0) {
      model->body_pos[right_hand_anchor_id_ * 3 + 0] = hand_off_x;
      model->body_pos[right_hand_anchor_id_ * 3 + 1] = -hand_off_y;
      model->body_pos[right_hand_anchor_id_ * 3 + 2] = hand_off_z;
    }
    if (left_hand_anchor_id_ >= 0) {
      model->body_pos[left_hand_anchor_id_ * 3 + 0] = hand_off_x;
      model->body_pos[left_hand_anchor_id_ * 3 + 1] = hand_off_y;
      model->body_pos[left_hand_anchor_id_ * 3 + 2] = hand_off_z;
    }
  }

  // 3. Apply initial pose on Reset or whenever Pose Index / Init X / Y / Yaw move
  int key_idx = 0;
  if (model->nkey > 0 && !residual_.parameters_.empty()) {
    key_idx = std::clamp(static_cast<int>(std::round(residual_.parameters_[0])),
                         0, model->nkey - 1);
  }
  double init_x =
      (residual_.parameters_.size() >= 8) ? residual_.parameters_[7] : 1.2;
  double init_y =
      (residual_.parameters_.size() >= 9) ? residual_.parameters_[8] : 0.0;
  double init_yaw =
      (residual_.parameters_.size() >= 10) ? residual_.parameters_[9] : 0.0;

  if (needs_initial_pose_ || key_idx != last_key_idx_ ||
      std::abs(init_x - last_init_x_) > 1e-6 ||
      std::abs(init_y - last_init_y_) > 1e-6 ||
      std::abs(init_yaw - last_init_yaw_) > 1e-6) {
    ApplyInitialPose(model, data);
  }

  // 4. Periodic state telemetry every 0.10s of simulation time
  if (data->time < last_debug_log_time_ ||
      data->time - last_debug_log_time_ >= 0.10) {
    LogDebugState(model, data, "STEP_DEBUG");
    last_debug_log_time_ = data->time;
  }

  // 5. Sync mocap bodies from bicycle_0 local coordinates into world coordinates
  if (model->nkey <= 0 || model->nmocap < kNumMocapMarkers) return;

  const mjtNum* key_mpos = model->key_mpos + key_idx * (3 * model->nmocap);
  for (int i = 0; i < kNumMocapMarkers; ++i) {
    BikeLocalToWorld(data, bike_root_body_id_, key_mpos + 3 * i,
                     data->mocap_pos + 3 * i);
  }
}

void BiCleS1Human::ModifyScene(const mjModel* model, const mjData* data,
                               mjvScene* scene) const {
  if (model->nkey <= 0 || model->nmocap < kNumMocapMarkers) return;

  int key_idx = 0;
  if (!residual_.parameters_.empty()) {
    key_idx = std::clamp(static_cast<int>(std::round(residual_.parameters_[0])),
                         0, model->nkey - 1);
  }

  const mjtNum* key_mpos = model->key_mpos + key_idx * (3 * model->nmocap);

  for (int i = 0; i < kNumMocapMarkers; ++i) {
    if (scene->ngeom >= scene->maxgeom) break;

    mjtNum pos[3];
    BikeLocalToWorld(data, bike_root_body_id_, key_mpos + 3 * i, pos);

    mjvGeom* geom = scene->geoms + scene->ngeom++;
    mjtNum size[3] = {0.035, 0.035, 0.035};
    mjtNum mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    float rgba[4] = {0.1f, 0.85f, 0.35f, 0.75f};

    mjv_initGeom(geom, mjGEOM_SPHERE, size, pos, mat, rgba);
  }

  // Visualize Human CoM (Red Sphere)
  if (bike_root_body_id_ >= 0 && human_total_mass_ > 1e-6 &&
      scene->ngeom < scene->maxgeom) {
    mjtNum human_com[3] = {0.0, 0.0, 0.0};
    for (int body_id : human_body_ids_) {
      mju_addToScl3(human_com, data->xipos + 3 * body_id,
                    model->body_mass[body_id] / human_total_mass_);
    }

    mjvGeom* geom = scene->geoms + scene->ngeom++;
    mjtNum size[3] = {0.045, 0.045, 0.045};
    mjtNum mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    float rgba[4] = {1.0f, 0.2f, 0.2f, 0.9f};

    mjv_initGeom(geom, mjGEOM_SPHERE, size, human_com, mat, rgba);
  }
}

}  // namespace mjpc