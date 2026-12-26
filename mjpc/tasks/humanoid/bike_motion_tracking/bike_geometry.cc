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

#include "mjpc/tasks/humanoid/bike_motion_tracking/bike_motion_tracking.h"

#include <algorithm>
#include <cmath>

namespace mjpc::humanoid::bikedyma_tarbreak_detail {
namespace {

constexpr double kSteerPivot[3] = {0.310, 0.0, 0.720};
constexpr double kSteerAxis[3] = {-0.309017, 0.0, 0.951057};
constexpr double kLeftGripLocal[3] = {-0.039473, 0.216021, 0.193528};
constexpr double kRightGripLocal[3] = {-0.039473, -0.216021, 0.193528};

}  // namespace

void ComputeBikeForwardYawQuat(const mjModel* model, const mjData* data,
                               double fallback_yaw_rad, double q_out[4]) {
  const double world_up[3] = {0.0, 0.0, 1.0};
  const double local_fwd[3] = {1.0, 0.0, 0.0};

  // Use the unified coordinated-turn + rotational-accel lean angle from transition.cc
  // Negative sign matches world_y[2] roll convention in ResidualFn2.
  double lean_angle_rad = -data->userdata[10] * kPi / 180.0;

  double q_yaw[4], q_roll[4];
  mju_axisAngle2Quat(q_yaw, world_up, fallback_yaw_rad);
  mju_axisAngle2Quat(q_roll, local_fwd, lean_angle_rad);
  mju_mulQuat(q_out, q_yaw, q_roll);
}

void ComputeSteerGripTargets(const mjModel* model, const mjData* data,
                             double steer_angle_rad, double target_lhand[3],
                             double target_rhand[3]) {
  double axis_unit[3] = {kSteerAxis[0], kSteerAxis[1], kSteerAxis[2]};
  mju_normalize3(axis_unit);

  double q_steer[4];
  mju_axisAngle2Quat(q_steer, axis_unit, steer_angle_rad);

  double rot_left[3], rot_right[3];
  mju_rotVecQuat(rot_left, kLeftGripLocal, q_steer);
  mju_rotVecQuat(rot_right, kRightGripLocal, q_steer);

  double local_lhand[3], local_rhand[3];
  mju_add3(local_lhand, kSteerPivot, rot_left);
  mju_add3(local_rhand, kSteerPivot, rot_right);

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle");
  if (bike_id >= 0) {
    const double* bike_pos = data->xpos + 3 * bike_id;
    const double* bike_quat = data->xquat + 4 * bike_id;
    mju_rotVecQuat(target_lhand, local_lhand, bike_quat);
    mju_rotVecQuat(target_rhand, local_rhand, bike_quat);
    mju_addTo3(target_lhand, bike_pos);
    mju_addTo3(target_rhand, bike_pos);
  } else {
    mju_copy3(target_lhand, local_lhand);
    mju_copy3(target_rhand, local_rhand);
  }
}

}  // namespace mjpc::humanoid::bikedyma_tarbreak_detail
