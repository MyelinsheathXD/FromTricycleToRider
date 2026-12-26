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

#include "mjpc/tasks/bicycle_balance/bicycle_balance.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {
void GetChassisHeading(const mjData* data, double& hx, double& hy) {
  double qw = data->qpos[3];
  double qx = data->qpos[4];
  double qy = data->qpos[5];
  double qz = data->qpos[6];

  double fx = 1.0 - 2.0 * (qy * qy + qz * qz);
  double fy = 2.0 * (qx * qy + qw * qz);
  double norm = std::sqrt(fx * fx + fy * fy);
  hx = (norm > 1e-6) ? (fx / norm) : 1.0;
  hy = (norm > 1e-6) ? (fy / norm) : 0.0;
}
}  // namespace

std::string BicycleBalance::XmlPath() const {
  return GetModelPath("bicycle_balance/task.xml");
}

std::string BicycleBalance::XmlPath2() const {
  return GetModelPath("bicycle_balance/task.xml");
}

std::string BicycleBalance::Name() const {
  return "Bicycle Balance";
}

void BicycleBalance::ResidualFn::Residual(const mjModel* model,
                                         const mjData* data,
                                         double* residual) const {
  int counter = 0;

  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_up = SensorByName(model, data, "chassis_up");
  double* chassis_vel = SensorByName(model, data, "chassis_vel");
  double* chassis_angvel = SensorByName(model, data, "chassis_angvel");
  double* total_com = SensorByName(model, data, "total_com");
  double* total_com_vel = SensorByName(model, data, "total_com_vel");
  double com_shift_pos = *SensorByName(model, data, "com_shift_pos");
  double com_shift_vel = *SensorByName(model, data, "com_shift_vel");

  // 1 scalar: relative front wheel steering angle (rad) & angular rate (rad/s)
  double rel_front_wheel_angle = *SensorByName(model, data, "steer_angle");
  double rel_front_wheel_vel = *SensorByName(model, data, "steer_vel");

  // 3 x 3D vectors: orthogonal axes [x, y, z] of the entire front wheel trunk
  double* front_trunk_x = SensorByName(model, data, "front_trunk_x");  // forward rolling direction
  double* front_trunk_y = SensorByName(model, data, "front_trunk_y");  // left axle direction
  double* front_trunk_z = SensorByName(model, data, "front_trunk_z");  // fork/vertical direction
  (void)front_trunk_x;
  (void)front_trunk_z;

  // Forward unit vector (hx, hy) and left-lateral unit vector (lx, ly)
  double hx = 1.0, hy = 0.0;
  GetChassisHeading(data, hx, hy);
  double lx = -hy;
  double ly = hx;

  // ---------- Residuals 0..1: Upright Balance (Balance) ----------
  double roll_lat = chassis_up[0] * lx + chassis_up[1] * ly;
  double frame_roll_angle = std::atan2(roll_lat, std::max(0.1, chassis_up[2]));
  double left_roll_rate = -(chassis_angvel[0] * hx + chassis_angvel[1] * hy);

  double com_lat_offset = (total_com[0] - chassis_pos[0]) * lx +
                          (total_com[1] - chassis_pos[1]) * ly;
  double com_height = std::max(0.15, total_com[2]);
  double pend_angle = std::atan2(com_lat_offset, com_height);

  double v_com_lat = (total_com_vel[0] - chassis_vel[0]) * lx +
                     (total_com_vel[1] - chassis_vel[1]) * ly;
  double v_com_z = total_com_vel[2];
  double r_sq = com_lat_offset * com_lat_offset + com_height * com_height;
  double pend_rate = (v_com_lat * com_height - com_lat_offset * v_com_z) / r_sq;

  // Couple relative front wheel angle & 3D front trunk tilt into roll recovery
  double steer_align_err = rel_front_wheel_angle - 1.8 * frame_roll_angle;
  double trunk_roll_err = front_trunk_y[2];

  residual[counter++] = 1.80 * frame_roll_angle + 0.50 * left_roll_rate + 0.15 * trunk_roll_err;
  residual[counter++] = 2.00 * pend_angle + 0.55 * pend_rate - 0.12 * steer_align_err + 0.03 * rel_front_wheel_vel;

  // ---------- Residual 2: Keep Moving Forward (ForwardSpeed) ----------
  double target_speed = parameters_[0];
  double v_forward = chassis_vel[0] * hx + chassis_vel[1] * hy;
  residual[counter++] = v_forward - target_speed;

  // ---------- Residual 3: CoM Slider Damping (CoMTrim) ----------
  residual[counter++] = 0.05 * com_shift_pos + 0.15 * com_shift_vel;

  // ---------- Residuals 4..6: Low-Resistance Actuator Effort (ControlEffort) ----------
  residual[counter++] = 0.20 * data->ctrl[0];  // rear_drive
  residual[counter++] = 0.15 * data->ctrl[1];  // steer_ctrl_29
  residual[counter++] = 0.20 * data->ctrl[2];  // com_shift_drive

  CheckSensorDim(model, counter);
}

}  // namespace mjpc