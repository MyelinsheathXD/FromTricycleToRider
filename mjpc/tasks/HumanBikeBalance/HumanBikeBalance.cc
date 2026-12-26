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

#include "mjpc/tasks/HumanBikeBalance/HumanBikeBalance.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

void GetChassisHeading(const mjModel* model, const mjData* data,
                       double& hx, double& hy) {
  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle_0");
  if (bike_id >= 0) {
    const double* xmat = data->xmat + 9 * bike_id;
    double fx = xmat[0];
    double fy = xmat[3];
    double norm = std::sqrt(fx * fx + fy * fy);
    hx = (norm > 1e-6) ? (fx / norm) : 1.0;
    hy = (norm > 1e-6) ? (fy / norm) : 0.0;
    return;
  }
  hx = 1.0;
  hy = 0.0;
}

struct DebugSnapshot {
  double sim_time;
  double target_speed;
  double v_forward;
  double chassis_pos[3];
  double frame_roll_deg;
  double roll_rate_deg_s;
  double pend_angle_deg;
  double pend_rate_deg_s;
  double total_com_lat;
  double total_com_z;
  double human_lat_offset;
  double human_lat_vel;
  double torso_up_z;
  double steer_angle_deg;
  double steer_vel_deg_s;
  double trunk_roll_err;
  double ctrl_abdomen_x;
  double ctrl_hip_x_r;
  double ctrl_hip_x_l;
  double ctrl_sh1_r;
  double ctrl_sh2_r;
  double ctrl_elbow_r;
  double ctrl_sh1_l;
  double ctrl_sh2_l;
  double ctrl_elbow_l;
  double ctrl_rear_drive;
  double res[5];
};

void MaybeLogDebugState(const mjModel* model, const mjData* data,
                        const DebugSnapshot& s) {
  static std::mutex log_mutex;
  static double last_main_sim_time = -1.0;
  static double last_logged_sim_time = -1.0;
  static int log_count = 0;

  std::lock_guard<std::mutex> lock(log_mutex);

  // Filter out iLQG future rollout threads:
  // Main simulation advances monotonically in small dt steps (or resets to ~0).
  bool is_reset = (s.sim_time < 0.05 && last_main_sim_time > 0.2);
  bool is_forward_step =
      (s.sim_time >= last_main_sim_time) &&
      ((s.sim_time - last_main_sim_time) < 0.1 || last_main_sim_time < 0.0);

  if (!is_reset && !is_forward_step) {
    return;  // Ignore planner rollout evaluations
  }
  last_main_sim_time = s.sim_time;

  if (is_reset) {
    last_logged_sim_time = -1.0;
  }

  // Log every 1.0 second of simulation time (and immediately at t=0)
  if (last_logged_sim_time >= 0.0 &&
      (s.sim_time - last_logged_sim_time) < 1.0) {
    return;
  }
  last_logged_sim_time = s.sim_time;
  ++log_count;

  auto body_xyz_str = [&](const char* name) -> std::string {
    int id = mj_name2id(model, mjOBJ_BODY, name);
    if (id < 0) return "N/A";
    const double* p = data->xpos + 3 * id;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "(%.3f, %.3f, %.3f)", p[0], p[1], p[2]);
    return std::string(buf);
  };

  auto body_dist = [&](const char* b1_name, const char* b2_name) -> double {
    int b1 = mj_name2id(model, mjOBJ_BODY, b1_name);
    int b2 = mj_name2id(model, mjOBJ_BODY, b2_name);
    if (b1 < 0 || b2 < 0) return -1.0;
    const double* p1 = data->xpos + 3 * b1;
    const double* p2 = data->xpos + 3 * b2;
    double dx = p1[0] - p2[0], dy = p1[1] - p2[1], dz = p1[2] - p2[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  };

  auto site_delta = [&](const char* s1_name, const char* s2_name,
                        double out_d[3]) -> double {
    int id1 = mj_name2id(model, mjOBJ_SITE, s1_name);
    int id2 = mj_name2id(model, mjOBJ_SITE, s2_name);
    if (id1 < 0 || id2 < 0) {
      out_d[0] = out_d[1] = out_d[2] = 0.0;
      return -1.0;
    }
    const double* p1 = data->site_xpos + 3 * id1;
    const double* p2 = data->site_xpos + 3 * id2;
    out_d[0] = p1[0] - p2[0];
    out_d[1] = p1[1] - p2[1];
    out_d[2] = p1[2] - p2[2];
    return std::sqrt(out_d[0] * out_d[0] + out_d[1] * out_d[1] +
                     out_d[2] * out_d[2]);
  };

  double d_seat[3], d_peg_r[3], d_peg_l[3];
  double seat_err = site_delta("pelvis_seat_site", "saddle_attach_site", d_seat);
  double peg_r_err = site_delta("right_foot_peg_site", "right_peg_site", d_peg_r);
  double peg_l_err = site_delta("left_foot_peg_site", "left_peg_site", d_peg_l);

  int pelvis_id = mj_name2id(model, mjOBJ_BODY, "pelvis");
  double pelvis_z_rel =
      (pelvis_id >= 0) ? (data->xpos[3 * pelvis_id + 2] - s.chassis_pos[2]) : 0.0;

  // Check which humanoid hinge joints are pinned against their XML limits
  std::string limited_joints;
  for (int j = 0; j < model->njnt; ++j) {
    if (model->jnt_type[j] == mjJNT_HINGE && model->jnt_limited[j]) {
      double q = data->qpos[model->jnt_qposadr[j]];
      double qmin = model->jnt_range[2 * j];
      double qmax = model->jnt_range[2 * j + 1];
      if (q <= qmin + 0.03 || q >= qmax - 0.03) {
        const char* jname = mj_id2name(model, mjOBJ_JOINT, j);
        if (jname) {
          char buf[64];
          std::snprintf(buf, sizeof(buf), "%s(%.1fdeg) ", jname, q * kRadToDeg);
          limited_joints += buf;
        }
      }
    }
  }
  if (limited_joints.empty()) limited_joints = "none";

  auto jnt_deg = [&](const char* name) -> double {
    int j = mj_name2id(model, mjOBJ_JOINT, name);
    if (j < 0) return 0.0;
    return data->qpos[model->jnt_qposadr[j]] * kRadToDeg;
  };

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "\n==================== [HumanBikeBalance Debug #" << log_count
      << " | sim_t=" << s.sim_time << "s] ====================\n";
  oss << "PARAMS & SPEED : target_speed=" << s.target_speed
      << " m/s | v_forward=" << s.v_forward
      << " m/s | chassis=" << body_xyz_str("bicycle_0") << "\n";
  oss << "BIKE PARTS     : rear_wheel=" << body_xyz_str("rear_wheel_7")
      << " | front_wheel=" << body_xyz_str("front_wheel_20")
      << " | bar_R=" << body_xyz_str("right_handlebar_attach_frame")
      << " | bar_L=" << body_xyz_str("left_handlebar_attach_frame") << "\n";
  oss << "BIKE ROLL/STEER: frame_roll=" << s.frame_roll_deg
      << " deg | roll_rate=" << s.roll_rate_deg_s
      << " deg/s | steer_angle=" << s.steer_angle_deg
      << " deg (vel=" << s.steer_vel_deg_s << " deg/s)\n";
  oss << "COMBINED CoM   : pend_angle=" << s.pend_angle_deg
      << " deg | pend_rate=" << s.pend_rate_deg_s
      << " deg/s | lat_offset=" << s.total_com_lat
      << " m | com_z=" << s.total_com_z << " m\n";
  oss << "UPPER BODY XYZ : head=" << body_xyz_str("head")
      << " | torso=" << body_xyz_str("torso")
      << " | waist=" << body_xyz_str("waist_lower")
      << " | pelvis=" << body_xyz_str("pelvis")
      << " (dz=" << pelvis_z_rel << " m)\n";
  oss << "ARMS & HANDS R : upper=" << body_xyz_str("upper_arm_right")
      << " | lower=" << body_xyz_str("lower_arm_right")
      << " | hand=" << body_xyz_str("hand_right")
      << " | grip_err="
      << body_dist("right_hand_attach_frame", "right_handlebar_attach_frame") *
             1000.0
      << " mm\n";
  oss << "ARMS & HANDS L : upper=" << body_xyz_str("upper_arm_left")
      << " | lower=" << body_xyz_str("lower_arm_left")
      << " | hand=" << body_xyz_str("hand_left")
      << " | grip_err="
      << body_dist("left_hand_attach_frame", "left_handlebar_attach_frame") *
             1000.0
      << " mm\n";
  oss << "LEGS & FEET R  : thigh=" << body_xyz_str("thigh_right")
      << " | shin=" << body_xyz_str("shin_right")
      << " | foot=" << body_xyz_str("foot_right")
      << " | peg_err=" << peg_r_err * 1000.0 << " mm\n";
  oss << "LEGS & FEET L  : thigh=" << body_xyz_str("thigh_left")
      << " | shin=" << body_xyz_str("shin_left")
      << " | foot=" << body_xyz_str("foot_left")
      << " | peg_err=" << peg_l_err * 1000.0 << " mm\n";
  oss << "SEAT ALIGNMENT : seat_err=" << seat_err * 1000.0 << " mm ("
      << d_seat[0] << ", " << d_seat[1] << ", " << d_seat[2] << ")\n";
  oss << "HUMAN JOINTS   : abd(x/y)=" << jnt_deg("abdomen_x") << "/"
      << jnt_deg("abdomen_y") << " | hip_y(R/L)="
      << jnt_deg("hip_y_right") << "/" << jnt_deg("hip_y_left")
      << " | knee(R/L)=" << jnt_deg("knee_right") << "/"
      << jnt_deg("knee_left") << " | sh1(R/L)="
      << jnt_deg("shoulder1_right") << "/" << jnt_deg("shoulder1_left")
      << " | elb(R/L)=" << jnt_deg("elbow_right") << "/"
      << jnt_deg("elbow_left") << " deg\n";
  oss << "JOINT LIMITS   : " << limited_joints << "\n";
  oss << "ACTUATORS      : rear_drive=" << s.ctrl_rear_drive
      << " | abd_x=" << s.ctrl_abdomen_x
      << " | hip_x(R/L)=" << s.ctrl_hip_x_r << "/" << s.ctrl_hip_x_l
      << " | R_arm=(" << s.ctrl_sh1_r << "," << s.ctrl_sh2_r << ","
      << s.ctrl_elbow_r << ")"
      << " | L_arm=(" << s.ctrl_sh1_l << "," << s.ctrl_sh2_l << ","
      << s.ctrl_elbow_l << ")\n";
  oss << "RESIDUALS[0..4]: bal0=" << s.res[0] << " | bal1=" << s.res[1]
      << " | spd=" << s.res[2] << " | com_lat=" << s.res[3]
      << " | torso=" << s.res[4] << " | ncon=" << data->ncon << "\n";
  oss << "====================================================================================\n";

  std::string msg = oss.str();
  std::cout << msg << std::flush;

  std::ofstream outfile("human_bike_debug.log", std::ios::app);
  if (outfile.is_open()) {
    outfile << msg;
  }
}

}  // namespace

std::string HumanBikeBalance::XmlPath() const {
  return GetModelPath("HumanBikeBalance/task.xml");
}

std::string HumanBikeBalance::Name() const {
  return "HumanBikeBalance";
}

void HumanBikeBalance::ResidualFn::Residual(const mjModel* model,
                                            const mjData* data,
                                            double* residual) const {
  int counter = 0;

  double* chassis_pos = SensorByName(model, data, "chassis_pos");
  double* chassis_up = SensorByName(model, data, "chassis_up");
  double* chassis_vel = SensorByName(model, data, "chassis_vel");
  double* chassis_angvel = SensorByName(model, data, "chassis_angvel");

  // Subtree CoMs for bicycle_0 and human torso
  double* bike_com = SensorByName(model, data, "bike_com");
  double* bike_com_vel = SensorByName(model, data, "bike_com_vel");
  double* human_com = SensorByName(model, data, "human_com");
  double* human_com_vel = SensorByName(model, data, "human_com_vel");
  double* torso_up = SensorByName(model, data, "torso_up");

  int bike_id = mj_name2id(model, mjOBJ_BODY, "bicycle_0");
  int human_id = mj_name2id(model, mjOBJ_BODY, "torso");
  double m_bike = (bike_id >= 0) ? model->body_subtreemass[bike_id] : 1.0;
  double m_human = (human_id >= 0) ? model->body_subtreemass[human_id] : 1.0;
  double m_total = std::max(1e-6, m_bike + m_human);

  double total_com[3], total_com_vel[3];
  for (int i = 0; i < 3; ++i) {
    total_com[i] = (m_bike * bike_com[i] + m_human * human_com[i]) / m_total;
    total_com_vel[i] =
        (m_bike * bike_com_vel[i] + m_human * human_com_vel[i]) / m_total;
  }

  // 1 scalar: relative front wheel steering angle (rad) & angular rate (rad/s)
  double rel_front_wheel_angle = *SensorByName(model, data, "steer_angle");
  double rel_front_wheel_vel = *SensorByName(model, data, "steer_vel");

  // 3 x 3D vectors: orthogonal axes [x, y, z] of the entire front wheel trunk
  double* front_trunk_x = SensorByName(model, data, "front_trunk_x");
  double* front_trunk_y = SensorByName(model, data, "front_trunk_y");
  double* front_trunk_z = SensorByName(model, data, "front_trunk_z");
  (void)front_trunk_x;
  (void)front_trunk_z;

  // Forward unit vector (hx, hy) and left-lateral unit vector (lx, ly)
  double hx = 1.0, hy = 0.0;
  GetChassisHeading(model, data, hx, hy);
  double lx = -hy;
  double ly = hx;

  // ---------- Residuals 0..1: Upright Balance (Balance, dim=2) ----------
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

  double r0 =
      1.80 * frame_roll_angle + 0.50 * left_roll_rate + 0.15 * trunk_roll_err;
  double r1 = 2.00 * pend_angle + 0.55 * pend_rate -
              0.12 * steer_align_err + 0.03 * rel_front_wheel_vel;
  residual[counter++] = r0;
  residual[counter++] = r1;

  // ---------- Residual 2: Keep Moving Forward (ForwardSpeed, dim=1) ----------
  double target_speed = parameters_[0];
  double v_forward = chassis_vel[0] * hx + chassis_vel[1] * hy;
  double r2 = v_forward - target_speed;
  residual[counter++] = r2;

  // ---------- Residuals 3..4: Human CoM Shift & Posture (CoMTrim, dim=2) ----------
  double human_lat_offset = (human_com[0] - chassis_pos[0]) * lx +
                            (human_com[1] - chassis_pos[1]) * ly;
  double human_lat_vel = (human_com_vel[0] - chassis_vel[0]) * lx +
                         (human_com_vel[1] - chassis_vel[1]) * ly;
  double r3 = 0.25 * human_lat_offset + 0.15 * human_lat_vel;
  // Target ~30 deg forward cycling lean (cos(30 deg) ~= 0.866)
  double r4 = 0.60 * (0.85 - torso_up[2]);
  residual[counter++] = r3;
  residual[counter++] = r4;

  // ---------- Residuals 5..26: Actuator Effort (ControlEffort, dim=22) ----------
  // Actuators 0..20: human muscles; Actuator 21: rear_drive
  for (int i = 0; i < 21; ++i) {
    residual[counter++] = 0.12 * data->ctrl[i];
  }
  residual[counter++] = 0.20 * data->ctrl[21];

  CheckSensorDim(model, counter);

  // Periodic 1.0-second simulation-time debug logger
  DebugSnapshot snap{};
  snap.sim_time = data->time;
  snap.target_speed = target_speed;
  snap.v_forward = v_forward;
  snap.chassis_pos[0] = chassis_pos[0];
  snap.chassis_pos[1] = chassis_pos[1];
  snap.chassis_pos[2] = chassis_pos[2];
  snap.frame_roll_deg = frame_roll_angle * kRadToDeg;
  snap.roll_rate_deg_s = left_roll_rate * kRadToDeg;
  snap.pend_angle_deg = pend_angle * kRadToDeg;
  snap.pend_rate_deg_s = pend_rate * kRadToDeg;
  snap.total_com_lat = com_lat_offset;
  snap.total_com_z = com_height;
  snap.human_lat_offset = human_lat_offset;
  snap.human_lat_vel = human_lat_vel;
  snap.torso_up_z = torso_up[2];
  snap.steer_angle_deg = rel_front_wheel_angle * kRadToDeg;
  snap.steer_vel_deg_s = rel_front_wheel_vel * kRadToDeg;
  snap.trunk_roll_err = trunk_roll_err;
  snap.ctrl_abdomen_x = (model->nu > 2) ? data->ctrl[2] : 0.0;
  snap.ctrl_hip_x_r = (model->nu > 3) ? data->ctrl[3] : 0.0;
  snap.ctrl_hip_x_l = (model->nu > 9) ? data->ctrl[9] : 0.0;
  snap.ctrl_sh1_r = (model->nu > 15) ? data->ctrl[15] : 0.0;
  snap.ctrl_sh2_r = (model->nu > 16) ? data->ctrl[16] : 0.0;
  snap.ctrl_elbow_r = (model->nu > 17) ? data->ctrl[17] : 0.0;
  snap.ctrl_sh1_l = (model->nu > 18) ? data->ctrl[18] : 0.0;
  snap.ctrl_sh2_l = (model->nu > 19) ? data->ctrl[19] : 0.0;
  snap.ctrl_elbow_l = (model->nu > 20) ? data->ctrl[20] : 0.0;
  snap.ctrl_rear_drive = (model->nu > 21) ? data->ctrl[21] : 0.0;
  snap.res[0] = r0;
  snap.res[1] = r1;
  snap.res[2] = r2;
  snap.res[3] = r3;
  snap.res[4] = r4;

  MaybeLogDebugState(model, data, snap);
}

}  // namespace mjpc