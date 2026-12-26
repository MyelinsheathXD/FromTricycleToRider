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

#include "mjpc/tasks/humanoid/motion_tracking/motion_tracking.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <string>
#include <tuple>

#include <mujoco/mujoco.h>
#include "mjpc/utilities.h"
#include <math.h> 
#include <cmath>

#define PI 3.14159265

namespace {
// compute interpolation between mocap frames
std::tuple<int, int, double, double> ComputeInterpolationValues(double index,
                                                                int max_index) {
  int index_0 = std::floor(std::clamp(index, 0.0, (double)max_index));
  int index_1 = std::min(index_0 + 1, max_index);

  double weight_1 = std::clamp(index, 0.0, (double)max_index) - index_0;
  double weight_0 = 1.0 - weight_1;

  return {index_0, index_1, weight_0, weight_1};
}

// Hardcoded constant matching keyframes from CMU mocap dataset.
constexpr double kFps = 30.0;

constexpr int kMotionLengths[] = {
    121,  // Jump - CMU-CMU-02-02_04
    154,  // Kick Spin - CMU-CMU-87-87_01
    115,  // Spin Kick - CMU-CMU-88-88_06
    78,   // Cartwheel (1) - CMU-CMU-88-88_07
    145,  // Crouch Flip - CMU-CMU-88-88_08
    188,  // Cartwheel (2) - CMU-CMU-88-88_09
    260,  // Monkey Flip - CMU-CMU-90-90_19
    279,  // Dance - CMU-CMU-103-103_08
    39,   // Run - CMU-CMU-108-108_13
    510,  // Walk - CMU-CMU-137-137_40
    //2066,  // Walk1 - CMU-CMU-137-137_40
    59,  // Walk1 - CMU-CMU-137-137_40
    14,  // Walk1 - CMU-CMU-137-137_40
    14,  // aaboxwalk
    38,  // swordslice
    30,  // walkfMarathon
    34,  // walkBack
    41,  // walkStLeft
    41,  // walkstRight
    68,  // idle
};

// return length of motion trajectory
int MotionLength(int id) { return kMotionLengths[id]; }

// return starting keyframe index for motion
int MotionStartIndex(int id) {
  int start = 0;
  for (int i = 0; i < id; i++) {
    start += MotionLength(i);
  }
  return start;
}

// names for humanoid bodies
const std::array<std::string, 16> body_names = {
    "pelvis",    "head",      "ltoe",  "rtoe",  "lheel",  "rheel",
    "lknee",     "rknee",     "lhand", "rhand", "lelbow", "relbow",
    "lshoulder", "rshoulder", "lhip",  "rhip",
};

}  // namespace

namespace mjpc::humanoid {

std::string HumanoidMotionTracking::XmlPath() const {
  return GetModelPath("humanoid/motion_tracking/task2.xml");
}
std::string HumanoidMotionTracking::Name() const {
  return "Humanoid Motion Tracking";
}

// ------------- Residuals for humanoid motion_tracking task -------------
//   Number of residuals:
//     Residual (0): Joint vel: minimise joint velocity
//     Residual (1): Control: minimise control
//     Residual (2-11): Tracking position: minimise tracking position error
//         for {root, head, toe, heel, knee, hand, elbow, shoulder, hip}.
//     Residual (11-20): Tracking velocity: minimise tracking velocity error
//         for {root, head, toe, heel, knee, hand, elbow, shoulder, hip}.
//   Number of parameters: 0
// ----------------------------------------------------------------
//double RootPosX,RootPosY,prev_index;
//double prev_index=0.0;
void HumanoidMotionTracking::ResidualFn2::Residual(const mjModel *model, const mjData *data,
                                  double *residual) const {
  // ----- get mocap frames ----- //



  
  // get motion start index
  int start = MotionStartIndex(current_mode_);
  // get motion trajectory length
  int length = MotionLength(current_mode_);


  //// legacy
  double t=std::fmod(data->time,length/kFps);
  double current_index = (t ) * kFps + start;
  int last_key_index = start + length - 1;



  // Positions:
  // We interpolate linearly between two consecutive key frames in order to
  // provide smoother signal for tracking.
  int key_index_0, key_index_1;
  double weight_0, weight_1;
  std::tie(key_index_0, key_index_1, weight_0, weight_1) =
      ComputeInterpolationValues(current_index, last_key_index);


  

  // ----- residual ----- //
  int counter = 0;


  // ----- action ----- //
  mju_copy(&residual[counter], data->ctrl, model->nu);
  counter += model->nu;

  // ----- position ----- //
  // Compute interpolated frame.
  auto get_body_mpos = [&](const std::string &body_name, double result[3]) {
    std::string mocap_body_name = "mocap[" + body_name + "]";
    int mocap_body_id = mj_name2id(model, mjOBJ_BODY, mocap_body_name.c_str());
    assert(0 <= mocap_body_id);
    int body_mocapid = model->body_mocapid[mocap_body_id];
    assert(0 <= body_mocapid);

    // current frame
    mju_scl3(
        result,
        model->key_mpos + model->nmocap * 3 * key_index_0 + 3 * body_mocapid,
        weight_0);

    // next frame
    mju_addToScl3(
        result,
        model->key_mpos + model->nmocap * 3 * key_index_1 + 3 * body_mocapid,
        weight_1);
        
  };

  auto get_body_sensor_pos = [&](const std::string &body_name,
                                 double result[3]) {
    std::string pos_sensor_name = "tracking_pos[" + body_name + "]";
    double *sensor_pos = SensorByName(model, data, pos_sensor_name.c_str());
    mju_copy3(result, sensor_pos);
  };

  // compute marker and sensor averages
  double avg_mpos[3] = {0};
  double avg_sensor_pos[3] = {0};
  int num_body = 0;
    if (key_index_0<data->userdata[2])
    {
      std::string pos_sensor_name = "tracking_pos[pelvis]";
      double *sensor_pos = SensorByName(model, data, pos_sensor_name.c_str());
      data->userdata[0]=sensor_pos[0];
      data->userdata[1]=sensor_pos[1];

    }
  double avg_MposDelta[3] = {data->userdata[0],data->userdata[1],0};
  
  double QuatRot[4] ={1.0,0.0,0.0,0.0};
  const double Axis[3] ={0.0,0.0,1.0};
  mju_axisAngle2Quat(QuatRot, Axis, parameters_[2]*PI/180.0);

  for (const auto &body_name : body_names) {
    double body_mpos[3];
    double body_sensor_pos[3];
    get_body_mpos(body_name, body_mpos);
    mju_rotVecQuat(body_mpos,  body_mpos, QuatRot);
    mju_addTo3(body_mpos, avg_MposDelta);
    mju_addTo3(avg_mpos, body_mpos);
    get_body_sensor_pos(body_name, body_sensor_pos);
    mju_addTo3(avg_sensor_pos, body_sensor_pos);
    num_body++;
  }
  mju_scl3(avg_mpos, avg_mpos, 1.0/num_body);
  mju_scl3(avg_sensor_pos, avg_sensor_pos, 1.0/num_body);

  // residual for averages
  mju_sub3(&residual[counter], avg_mpos, avg_sensor_pos);
  counter += 3;

  for (const auto &body_name : body_names) {
    double body_mpos[3];
    get_body_mpos(body_name, body_mpos);
    mju_rotVecQuat(body_mpos,  body_mpos, QuatRot);
    mju_addTo3(body_mpos, avg_MposDelta);

    // current position
    double body_sensor_pos[3];
    get_body_sensor_pos(body_name, body_sensor_pos);

    mju_subFrom3(body_mpos, avg_mpos);
    mju_subFrom3(body_sensor_pos, avg_sensor_pos);

    mju_sub3(&residual[counter], body_mpos, body_sensor_pos);

    counter += 3;
  }

  data->userdata[2]=(double)key_index_0;


  CheckSensorDim(model, counter);
}

// --------------------- Transition for humanoid task -------------------------
//   Set `data->mocap_pos` based on `data->time` to move the mocap sites.
//   Linearly interpolate between two consecutive key frames in order to
//   smooth the transitions between keyframes.
// ----------------------------------------------------------------------------
void HumanoidMotionTracking::TransitionLocked(mjModel *model, mjData *d) {
  // get motion start index
  int start = MotionStartIndex(mode);
  // get motion trajectory length
  int length = MotionLength(mode);





    // check for motion switch
  if (residual_.current_mode_ != mode || d->time == 0.0) {
    residual_.current_mode_ = mode;       // set motion id
    residual_.reference_time_ = d->time;  // set reference time

    // set initial state
    // mju_copy(d->qpos, model->key_qpos + model->nq * start, model->nq);
    // mju_copy(d->qvel, model->key_qvel + model->nv * start, model->nv);


  }

  // indices
  double t=std::fmod(d->time,length/ kFps);
  double current_index = (t) * kFps + start;
  int last_key_index = start + length - 1;
  //end legacy

  // Positions:
  // We interpolate linearly between two consecutive key frames in order to
  // provide smoother signal for tracking.
  int key_index_0, key_index_1;
  double weight_0, weight_1;
  std::tie(key_index_0, key_index_1, weight_0, weight_1) =
      ComputeInterpolationValues(current_index, last_key_index);

    if (residual_.prevkeyframe>key_index_0)
    {
      std::string pos_sensor_name = "tracking_pos[pelvis]";
      double *sensor_pos = SensorByName(model, d, pos_sensor_name.c_str());
      d->userdata[0]=sensor_pos[0];
      d->userdata[1]=sensor_pos[1];
    }
    
  mj_markStack(d);

  mjtNum *mocap_pos_0 = mj_stackAllocNum(d, 3 * model->nmocap);
  mjtNum *mocap_pos_1 = mj_stackAllocNum(d, 3 * model->nmocap);

  // Compute interpolated frame.
  mju_scl(mocap_pos_0, model->key_mpos + model->nmocap * 3 * key_index_0,
          weight_0, model->nmocap * 3);

  mju_scl(mocap_pos_1, model->key_mpos + model->nmocap * 3 * key_index_1,
          weight_1, model->nmocap * 3);

  mju_copy(d->mocap_pos, mocap_pos_0, model->nmocap * 3);
  mju_addTo(d->mocap_pos, mocap_pos_1, model->nmocap * 3);



  

    
  double QuatRot[4] ={1.0,0.0,0.0,0.0};
  const double Axis[3] ={0.0,0.0,1.0};
  double body_mposM[3] ={0.0,0.0,0.0};
  mju_axisAngle2Quat(QuatRot, Axis, parameters[2]*PI/180.0);


  for (size_t i = 0; i < model->nmocap*3; i++)
  {
    //double body_mpos[3];    
    //get_body_mpos(i, body_mpos);
    body_mposM[0]=d->mocap_pos[i*3+0];
    body_mposM[1]=d->mocap_pos[i*3+1];
    body_mposM[2]=d->mocap_pos[i*3+2];
    // body_mposM[0]=body_mpos[0];
    // body_mposM[1]=body_mpos[1];
    // body_mposM[2]=body_mpos[2];
    mju_rotVecQuat(body_mposM,  body_mposM, QuatRot);

    //d->mocap_pos[i*3+0]=d->mocap_pos[i*3+0]+residual_.pelvisPosSensor[0];
    //d->mocap_pos[i*3+1]=d->mocap_pos[i*3+1]+residual_.pelvisPosSensor[1];

    //d->mocap_pos[i*3+0]=body_mposM[0]+residual_.pelvisPosSensor[0];
    d->mocap_pos[i*3+0]=body_mposM[0]+d->userdata[0];
    //d->mocap_pos[i*3+1]=body_mposM[1]+residual_.pelvisPosSensor[1];
    d->mocap_pos[i*3+1]=body_mposM[1]+d->userdata[1];
    d->mocap_pos[i*3+2]=body_mposM[2];
  }

  residual_.prevkeyframe=key_index_0;
  

  mj_freeStack(d);
}
}  // namespace mjpc::humanoid
