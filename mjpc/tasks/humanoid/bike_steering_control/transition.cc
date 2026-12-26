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
#include <tuple>

#include <mujoco/mujoco.h>

namespace mjpc::humanoid {

void HumanoidBikeSteeringControl::TransitionLocked(mjModel *model, mjData *d) {
  using namespace trackbike_dyma_detail;

  int start = MotionStartIndex(mode);
  int length = MotionLength(mode);

  if (residual_.current_mode_ != mode || d->time == 0.0) {
    residual_.current_mode_ = mode;
    residual_.reference_time_ = d->time;
    residual_.prevkeyframe = start;
  }

  double t = std::fmod(d->time, length / kFps);
  double current_index = t * kFps + start;
  int last_key_index = start + length - 1;

  int key_index_0, key_index_1;
  double weight_0, weight_1;
  std::tie(key_index_0, key_index_1, weight_0, weight_1) =
      ComputeInterpolationValues(current_index, last_key_index);

  d->userdata[0] = 0.0;
  d->userdata[1] = 0.0;

  mj_markStack(d);

  mjtNum *mocap_pos_0 = mj_stackAllocNum(d, 3 * model->nmocap);
  mjtNum *mocap_pos_1 = mj_stackAllocNum(d, 3 * model->nmocap);

  mju_scl(mocap_pos_0, model->key_mpos + model->nmocap * 3 * key_index_0,
          weight_0, model->nmocap * 3);
  mju_scl(mocap_pos_1, model->key_mpos + model->nmocap * 3 * key_index_1,
          weight_1, model->nmocap * 3);

  mju_copy(d->mocap_pos, mocap_pos_0, model->nmocap * 3);
  mju_addTo(d->mocap_pos, mocap_pos_1, model->nmocap * 3);

  // Read lean command from virtual actuator (ctrlrange [-1, 1] -> [-25, 25] deg)
  constexpr double kMaxLeanDeg = 25.0;
  int lean_act_id = mj_name2id(model, mjOBJ_ACTUATOR, "lean_command");
  double lean_deg = (lean_act_id >= 0) ? (d->ctrl[lean_act_id] * kMaxLeanDeg)
                                       : parameters[6];
  const double upper_lean_rad = lean_deg * kPi / 180.0;

  double QuatRot[4] = {1.0, 0.0, 0.0, 0.0};
  double body_mposM[3] = {0.0, 0.0, 0.0};
  ComputeBikeForwardYawQuat(model, d, parameters[2] * kPi / 180.0, QuatRot);

  for (int i = 0; i < model->nmocap; i++) {
    body_mposM[0] = d->mocap_pos[i * 3 + 0];
    body_mposM[1] = d->mocap_pos[i * 3 + 1];
    body_mposM[2] = d->mocap_pos[i * 3 + 2];

    if (IsUpperBodyLeanPart(BodyName(i))) {
      ApplyUpperBodyLean(body_mposM, upper_lean_rad);
    }

    mju_rotVecQuat(body_mposM, body_mposM, QuatRot);

    d->mocap_pos[i * 3 + 0] = body_mposM[0] + d->userdata[0];
    d->mocap_pos[i * 3 + 1] = body_mposM[1] + d->userdata[1];
    d->mocap_pos[i * 3 + 2] = body_mposM[2];
  }

  // Read target steer angle directly from parameters[5] (residual_SteerAngle in task2.xml)
  double steer_deg = parameters[5];
  double target_steer_rad = steer_deg * kPi / 180.0;
  double target_lhand[3], target_rhand[3];
  ComputeSteerGripTargets(model, d, target_steer_rad, target_lhand,
                          target_rhand);

  int lhand_body_id = mj_name2id(model, mjOBJ_BODY, "steer_lhand_vis");
  int rhand_body_id = mj_name2id(model, mjOBJ_BODY, "steer_rhand_vis");
  if (lhand_body_id >= 0) {
    mju_copy3(model->body_pos + 3 * lhand_body_id, target_lhand);
  }
  if (rhand_body_id >= 0) {
    mju_copy3(model->body_pos + 3 * rhand_body_id, target_rhand);
  }

  residual_.prevkeyframe = key_index_0;

  mj_freeStack(d);
}

} // namespace mjpc::humanoid