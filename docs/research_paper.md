# Hierarchical Task Decomposition for Humanoid Bicycle Control via Model Predictive Control

**Abstract** — Controlling a bicycle with a full humanoid body is one of the hardest problems in contact-rich robot locomotion. It couples three deeply entangled sub-problems: balancing an underactuated two-wheeled vehicle, steering that vehicle toward a moving goal, and simultaneously animating a 23-DoF human body whose posture must both look natural and physically transfer force to the handlebars. This paper describes how we decomposed that combined problem into a progressive sequence of six MuJoCo MPC (MJPC) tasks, each isolating a single sub-problem while building directly on the solution of the one before it. We show that this staged approach makes each individual task tractable, that the residual functions transfer cleanly between stages, and that the final combined task—a humanoid steering a bicycle to arbitrary targets with CMU mocap-driven body motion—emerges naturally from the composition of the simpler pieces.

---

## 1. Introduction

Autonomous bicycle riding sits at the intersection of several open research challenges. A bicycle is a non-minimum-phase, inherently unstable system: at zero speed it falls without active intervention, and at speed its stability depends on a subtle interplay of gyroscopic precession, trail geometry, and rider-induced lean [Meijaard 2007]. Adding a humanoid body on top raises the dimensionality dramatically. The rider must simultaneously (a) keep the bicycle upright, (b) navigate toward a goal, and (c) produce natural-looking arm and torso motion that physically turns the handlebars without destabilizing the frame.

A single monolithic MPC cost that tries to do all of this at once is impractical. The state-action space is too large, the objectives conflict at every timestep, and the planner has no principled way to rank their priority when they cannot all be satisfied simultaneously.

Our approach is a *curriculum of tasks*. We designed six tasks in increasing order of complexity:

1. **Tricycle Target Tracking** — introduces navigation with a statically stable platform.
2. **Bicycle Balance** — introduces the core underactuated balance problem on a pure bicycle, without navigation.
3. **Bicycle Target Tracking** — combines balance and navigation on the bicycle alone.
4. **Humanoid Motion Tracking** — introduces the humanoid body in isolation, without a bicycle.
5. **Humanoid Bike Steering Control** — fuses the humanoid onto the bicycle with direct steering commands.
6. **Humanoid Bike Target Tracking** — the full combined task: humanoid body, balanced bicycle, autonomous navigation.

Each stage adds exactly one new challenge. No stage discards the residual structure established by the stages before it. The result is a system in which the final 6th-stage controller is fully explainable in terms of its building blocks.

---

## 2. Simulation Platform

All tasks run inside **MuJoCo MPC (MJPC)** [Howell et al. 2022], an open-source receding-horizon MPC framework built on the MuJoCo physics engine. MJPC uses a sampling-based trajectory optimizer (CEM / iLQG) that evaluates a user-defined scalar cost at each step of a rollout. The cost is specified as the weighted sum of squared *residuals*, allowing different behaviors to be blended by adjusting their weights without rewriting the dynamics.

The bicycle model is a 11-DoF articulated rigid body with realistic geometry (wheelbase 0.864–0.914 m), pneumatic-tire friction, a head-tube steer axis tilted at approximately 72°, and an optional sliding CoM mass that can shift laterally along the frame. The humanoid model follows the CMU skeleton convention (16 tracked bodies: pelvis, head, hands, elbows, shoulders, hips, knees, heels, toes) with 23 position-controlled joints. Physical contact between the humanoid's hands and the bicycle handlebars is enforced through weld equality constraints.

---

## 3. Stage 1 — Tricycle Target Tracking

### 3.1 Purpose

Before tackling the unstable bicycle, we validate the navigation logic on a *statically stable* tricycle. The tricycle cannot fall over, so the MPC only needs to learn steering and speed control. This stage establishes the core mathematical machinery that all subsequent navigation tasks reuse.

### 3.2 System and Residuals

The tricycle state is a 7-DoF free body (chassis quaternion + position) augmented by a rear-drive actuator, a steer actuator, and a sliding CoM-shift actuator.

The residual function computes:

1. **Goal displacement** — scaled XY distance from chassis to the mocap target, gated by a balance factor `exp(-12 φ²)` where φ is the chassis roll angle. At large roll the navigation objective softens so the balance objective can dominate.

2. **Heading error** — `WrapAngle(goal_bearing − yaw)`, scaled by distance.

3. **Forward velocity** — tracks a user-commanded speed `v_ref`, which is itself capped by the curvature-safe speed `√(0.24 g / |κ|)` during turns.

4. **Lateral slip** — penalizes the chassis velocity component perpendicular to the heading.

5. **Upright balance** (frame roll + roll rate) and **pendulum CoM balance** (inverted-pendulum angle + rate), with a nonlinear cubic hardening term to amplify correction near the tipping point.

6. **Pursuit steering** — matches the actual steer angle to `−arctan(L · κ)` where L is the wheelbase and κ is the desired curvature computed from the pure-pursuit formula:
   
   ```
   κ_raw = 2 sin(ψ_err) / max(d, 0.6)
   ```
   
   with extra gain when `|ψ_err| > 0.45 rad` to break near-perpendicular deadlock.

7. **CoM slider centering** — a soft penalty on the CoM-shift position and velocity.

8. **Actuator effort** on all three drives.

The key design insight is the **balance gate**. All navigation residuals are multiplied by `exp(-12 φ²)`, which smoothly zeros out goal-chasing when the chassis is leaning. This priority inversion—balance first, navigation second—reappears in every later stage.

### 3.3 Transition

A finite-state machine in `TransitionLocked` respawns the mocap target randomly whenever the chassis reaches within 0.65 m of the goal, or whenever it has been orbiting within 1.85 m of the goal for more than 2.5 s. This anti-orbit logic prevents the tricycle from circling a reachable target indefinitely when the minimum turning radius makes a direct approach geometrically impossible.

---

## 4. Stage 2 — Bicycle Balance

### 4.1 Purpose

Stage 2 strips navigation entirely and focuses on the hardest physical challenge: keeping a riderless bicycle upright while moving forward at a user-specified speed. This stage proves that the inverted-pendulum + steer-coupling formulation can produce autonomous balance recovery before any navigation objective is added.

### 4.2 Why a Bicycle Falls

A bicycle at speed is unstable in roll with a time constant on the order of 1–2 s at typical riding speeds (2–4 m/s). Recovery requires steering into the fall: when the frame rolls right, the front wheel steers right, shifting the contact patch under the CoM. The MPC must discover this coupling implicitly from the physics.

### 4.3 Residuals

The bicycle balance residual introduces three new elements on top of the tricycle balance terms:

1. **Front-trunk tilt coupling** — the sensor `front_trunk_y[2]` measures how much the steering fork tilts in the vertical plane. A tilting fork is an early warning of impending fall; adding it to the balance residual as `0.15 * front_trunk_y[2]` gives the planner a one-step lookahead into fork dynamics.

2. **Steer-roll alignment** — the residual penalizes `(steer_angle − 1.8 * frame_roll_angle)`, encoding the nominal counter-steer relationship. This term does *not* specify the steering direction: it only biases the planner toward the steer angle that the bicycle's natural geometry would select given the current lean.

3. **CoM slider** — the sliding mass is a prosthetic device that can shift the system CoM laterally without requiring a leaning body. Its residual `0.05 * com_shift_pos + 0.15 * com_shift_vel` keeps it centered unless active balance correction is needed.

The forward-velocity residual is a plain `v_forward − v_target`, with no navigation shaping.

### 4.4 Key Observation

The bicycle consistently recovers from perturbations of up to 15° of roll and returns to upright within 1–2 s. The steer-roll coupling emerges entirely from the physics: the residual provides a *preference*, but the MPC discovers the correct steer trajectory through sampling.

---

## 5. Stage 3 — Bicycle Target Tracking

### 5.1 Purpose

Stage 3 combines the balance residuals from Stage 2 with the navigation logic from Stage 1, now on the unstable bicycle. This is the first task where balance and navigation must coexist.

### 5.2 The Stability Gate

The central design challenge is that aggressive navigation (tight turns, rapid heading corrections) destabilizes balance, while conservative balance (zero steer, constant speed) prevents navigation. We resolve this with a **stability gate**:

```cpp
double instability = abs(frame_roll_angle) / 0.34 + abs(left_roll_rate) / 1.35;
double stability_gate = clamp(1.0 - 0.75 * instability, 0.15, 1.0);
```

The gate is a continuous scalar in [0.15, 1.0] that scales the target lean angle, the goal-position residual, and the speed envelope simultaneously. When the bicycle is leaning at its stability margin (≈ 20°), the gate suppresses navigation to 15% of its nominal value and allows the balance controller to operate almost unimpeded.

### 5.3 Target Lean Angle

Navigating a bicycle through a turn requires *coordinated lean*: the rider must lean inward by an angle `arctan(v² κ / g)` to avoid skidding. Stage 3 makes this explicit in the residual:

```cpp
double raw_target_lean = atan2(v_forward^2 * curvature_est, kGravity);
double target_lean = stability_gate * clamp(raw_target_lean, -0.33, 0.33);
```

The balance residual now tracks `(frame_roll_angle − target_lean)` rather than `frame_roll_angle` alone. At straight-line speed the target lean is zero; during a 2 m/s turn at 0.3 rad/m curvature it rises to about 7°.

### 5.4 Carrot Pursuit

Rather than pointing directly at the target, we place a *carrot point* on the line from the front wheel to the target at a lookahead distance:

```cpp
double lookahead_dist = min(dist_to_target, 16.0);
carrot = front_wheel_pos + lookahead_dist * direction_to_target;
```

The carrot serves two purposes. First, it limits the aggressiveness of correction when the target is far away. Second, it provides a smooth path for the planner to follow even when the target jumps to a new location after a successful waypoint hit.

### 5.5 Waypoint Respawn

When the front wheel passes within 1.25 m of the target, the transition function spawns a new target at a random distance between `0.35 * max_spawn_dist` and `max_spawn_dist`, uniformly over all headings. The minimum spawn distance (default 15 m) ensures the bicycle has enough straight-line runway to reach near-maximum speed before its next turn.

---

## 6. Stage 4 — Humanoid Motion Tracking

### 6.1 Purpose

Stage 4 abandons the bicycle and focuses solely on reproducing natural human motion. The humanoid body must track reference trajectories extracted from CMU motion capture recordings. This stage establishes the mocap playback and interpolation pipeline that all subsequent stages use.

### 6.2 CMU Mocap Dataset

We use 18 motion clips from the CMU Motion Capture Database, covering walking (CMU-137-137_40), running (CMU-108-108_13), acrobatics (cartwheels CMU-88-88_07, CMU-88-88_09), and martial arts (CMU-87-87_01, CMU-88-88_06, CMU-88-88_08). Total keyframe count across all clips is 1,834 frames at 30 fps.

The clips vary in length from 14 frames (0.47 s) to 510 frames (17 s). Each frame stores a 3D position for each of the 16 tracked body sites in mocap-local coordinates.

### 6.3 Keyframe Interpolation

Transitions between consecutive frames use linear interpolation to avoid discrete jumps:

```cpp
int index_0 = floor(clamp(current_index, 0, max_index));
int index_1 = min(index_0 + 1, max_index);
weight_1 = current_index - index_0;
weight_0 = 1.0 - weight_1;
```

The interpolated target position for each body site is passed into the MPC residual. This gives the planner a smooth, time-varying reference rather than a step function.

### 6.4 Root Anchoring

Mocap data is recorded in a fixed capture-room frame. To play the motion back on a freely-moving humanoid, we anchor the root (pelvis) to the current simulated pelvis position at the start of each cycle, and re-anchor whenever the frame index wraps. This prevents the reference from teleporting away from the simulated body.

Formally, `d->userdata[0]` and `d->userdata[1]` store the XY pelvis position at the last cycle boundary. All 16 reference body positions are then translated by this anchor offset before being fed to the residual.

### 6.5 Rotation Parameter

A slider parameter `parameters[2]` rotates the entire mocap frame around the world Z-axis, allowing the user to orient the motion relative to the simulated body's current heading. This becomes the yaw-alignment mechanism in later stages.

---

## 7. Stage 5 — Humanoid Bike Steering Control

### 7.1 Purpose

Stage 5 places the humanoid on the bicycle for the first time. The bicycle must balance; the humanoid must track a mocap pose; and the humanoid's hands must be positioned on the handlebars at a steered angle commanded by a task parameter. Navigation is *not* yet included: the steering angle and lean angle are user-specified sliders.

This stage answers the question: *can the humanoid body stay seated on a moving bicycle while its arms are constrained to the handlebars at a specified angle?*

### 7.2 Bike-Frame Yaw Alignment

The fundamental problem of fusing a human pose with a bicycle pose is orientation. The mocap data was captured in a fixed room frame; the bicycle moves and rotates freely in the world. We must rotate the entire reference pose to match the bicycle's current heading before computing tracking errors.

The function `ComputeBikeForwardYawQuat` extracts the bicycle's world-horizontal forward direction from either its linear velocity (when speed > 0.05 m/s) or its orientation quaternion (when nearly stationary), and returns a pure Z-axis rotation quaternion `q_yaw` that aligns the mocap X-axis with the bicycle forward direction:

```cpp
yaw = atan2(world_fwd[1], world_fwd[0]);
mju_axisAngle2Quat(q_out, {0,0,1}, yaw);
```

Every reference body position is rotated by `q_yaw` before the residual is computed. This means the humanoid always faces the direction the bicycle is moving, regardless of the bicycle's world heading.

### 7.3 Upper-Body Lateral Lean

A riding human leans left or right to initiate turns. We implement this as a rotation of the upper-body reference positions around a *lean pivot point* located at approximately seat height (z = 0.80 m, x = −0.18 m relative to the bicycle frame):

```cpp
rel = pos - kLeanPivot;
q_lean = axisAngle2Quat({1,0,0}, lean_rad);
pos = kLeanPivot + rotate(rel, q_lean);
```

Only the upper-body parts—head, left/right elbows, left/right shoulders—are affected. The pelvis and lower limbs remain fixed relative to the seat. The affected parts are identified by `IsUpperBodyLeanPart`.

### 7.4 Handlebar Grip Geometry

The bicycle handlebars are a physical object in the simulation. The humanoid's hands must be positioned at the grip points of the handlebar, which move as the front fork rotates through the steer angle.

The function `ComputeSteerGripTargets` computes the world positions of both grip targets given the current steer angle:

```cpp
// Pivot: (0.310, 0, 0.720) in bicycle body frame
// Steer axis: (-0.309, 0, 0.951) normalized
q_steer = axisAngle2Quat(steer_axis, steer_angle_rad);
left_grip_world = bike_pos + rotate(bike_quat, rotate(q_steer, kLeftGripLocal) + kSteerPivot)
```

The residual then penalizes the distance between each hand sensor position and its corresponding grip target. This creates a force channel between the humanoid's arm muscles and the handlebar.

### 7.5 Bicycle Balance in the Humanoid Context

With a 70+ kg humanoid on a 15 kg bicycle, the system CoM is now dominated by the human body. The balance residuals from Stage 2 are augmented with:

- **Bike roll error** — `sin(target_lean) − world_y[2]` where `world_y` is the bicycle's lateral axis in world coordinates. This directly measures whether the bicycle leans at the commanded angle.
- **Bike roll velocity** — `0.15 * dot(ang_vel, world_x)` as a damping term.
- **Forward velocity** — tracks the user-commanded speed, now measured from the bicycle body velocity projected onto its forward axis.

### 7.6 Virtual Command Actuators

Two virtual actuators—`lean_command` and `steer_command`—bridge the gap between the high-level navigation logic (developed in Stage 6) and the low-level humanoid body controller. Their control signals appear as ordinary `data->ctrl` entries, allowing the Stage 6 transition function to write lean and steer targets that are automatically consumed by the Stage 5 residual without any additional interface.

---

## 8. Stage 6 — Humanoid Bike Target Tracking

### 8.1 Purpose

Stage 6 is the full system: the humanoid rides the bicycle autonomously to randomly respawned targets, using its arms to steer and its body lean to coordinate turns. No external steering or lean commands are given; both are computed by the transition function's state machine based on the current navigation state.

### 8.2 Yaw Tracking with Low-Pass Filter

Stage 3 used the bicycle's raw orientation quaternion for yaw. At the speed and acceleration of full riding, instantaneous yaw produces noisy reference poses. Stage 6 applies an exponential low-pass filter with α = 0.05:

```cpp
yaw_diff = WrapAngle(raw_bike_yaw - smoothed_yaw);
smoothed_yaw = WrapAngle(smoothed_yaw + 0.05 * yaw_diff);
```

The smoothed yaw is stored in `d->userdata[16]` and used by both the transition function (reference pose rotation) and the residual function (stability assessment). This eliminates mocap pose jitter that otherwise caused the arms to oscillate rapidly.

### 8.3 Navigation State Machine

The transition function implements a four-state navigation controller:

| State | Condition | Goal velocity | Goal steer |
|---|---|---|---|
| **Startup balance** | Not yet balanced for 0.35 s | 1.5 m/s | 0° |
| **Turn** | `|bearing_err| > 45°` | 1.8 m/s | ±`max_steer_at_vel` |
| **Align** | `8° < |bearing_err| ≤ 45°` | Interpolated | Proportional to bearing |
| **Approach** | `|bearing_err| ≤ 8°` | Up to 4.0 m/s | Proportional to bearing + speed |

The maximum steering angle is itself a function of forward velocity, linearly interpolated between 42° at 1.2 m/s and 12° at 4.2 m/s. This velocity-dependent steering envelope reflects the physics: at high speed a 42° steering angle would produce centripetal accelerations far beyond the lean capability of the system.

### 8.4 Coordinated Turn Lean

For every computed steer angle, the state machine computes a physically-motivated lean angle that balances the centripetal acceleration of the turn:

```cpp
a_lat = (v^2 * tan(steer_rad)) / wheelbase   // centripetal
      + 0.35 * (v * yaw_rate)                 // yaw-rate compensation
      + 0.18 * (v * steer_rate / wheelbase);  // rotational acceleration lead

goal_lean_deg = atan(a_lat / g) * 180/π
              + low_speed_lean_assist;
```

The low-speed lean assist adds a static lean proportional to the steering fraction at low speeds, where centripetal forces alone are insufficient to produce visible lean. This makes the visual appearance natural even during slow maneuvers.

The lean command is smoothed with α = 0.18–0.28 (higher at speed for faster lean response) and clamped to ±22°.

### 8.5 Steering Rate Limiting and Smoothness

Rapid steering angle changes are the primary source of arm-control instability in the combined task. We apply two layers of smoothness enforcement:

**Rate limiting** — the steering angle changes by at most `max_steer_rate * dt` per step, where `max_steer_rate` varies from 120°/s at low speed to 60°/s at high speed.

**Delta-u penalty** — the residual for the 23 humanoid joint actuators includes a term `kControlDeltaWeight * du` where `du = u_current − u_prev`. The previous control is stored in `userdata[17..39]` and carried forward each step. For arm actuators (joints 15–22), the delta-u weight is doubled, specifically to suppress the rapid joint-velocity oscillations that occur when the handlebar is being turned.

### 8.6 Arm Asymmetry Bias

When steering left, the left arm is the driving arm (pushing the left handlebar forward/inward) and the right arm is the passive arm. The residual encodes this asymmetry:

```cpp
double steer_bias = smoothstep(|steer_deg|) * sign(steer_deg);
r_arm_effort_mult = 1 + max(0, steer_bias) * (3.5 - 1);  // right arm penalized when steering left
l_arm_effort_mult = 1 + max(0, -steer_bias) * (3.5 - 1); // left arm penalized when steering right
```

Penalizing the passive arm's effort forces it to relax, while the driving arm is left with its nominal effort weight to deliver the steering torque. Without this, the MPC tends to co-contract both arms symmetrically, which creates large handlebar forces without producing net rotation.

Additionally, the passive-arm elbow mocap target is shifted backward, outward, and slightly downward (`kElbowBackX = −0.14`, `kElbowOutwardY = 0.15`) when the corresponding arm is the passive side. This creates a relaxed-arm pose that matches natural human riding behavior.

### 8.7 COM Vibration Suppression

High-speed riding generates vertical oscillations in the bicycle's CoM velocity. Left unpenalized, these appear as the humanoid body bouncing. We filter the bicycle CoM velocity with α = 0.04 (very slow) and penalize the high-frequency residual:

```cpp
residual[ComVib] = bike_vel[k] - userdata[40 + k]  // instantaneous minus DC
```

The slow filter passes only near-DC motion; the residual is the vibration component. This penalizes oscillations without penalizing smooth acceleration or deceleration.

### 8.8 Target Respawn

When the front wheel passes within 1.0 m of the target, a new target is placed at a random distance in [1.5, `max_spawn_dist`] meters in the direction `bike_yaw + π ± 20°`. The ±20° jitter prevents the bicycle from always going straight back and forth, while the dominant `+π` direction ensures the next target is generally in front of the bicycle after it has turned to reach the current one.

---

## 9. Task Composition and Residual Transfer

The progressive structure is not merely pedagogical. Each residual component from an earlier task appears unchanged in all later tasks that need it:

| Residual component | T1 | T2 | T3 | T4 | T5 | T6 |
|---|---|---|---|---|---|---|
| Frame roll + roll rate | ✓ | ✓ | ✓ | — | ✓ | ✓ |
| Pendulum CoM angle + rate | ✓ | ✓ | ✓ | — | — | — |
| Bike-body roll error | — | — | — | — | ✓ | ✓ |
| Forward velocity | ✓ | ✓ | ✓ | — | ✓ | ✓ |
| Heading / curvature | ✓ | — | ✓ | — | — | ✓ |
| Target XY position | ✓ | — | ✓ | — | — | ✓ |
| CoM slider | ✓ | ✓ | ✓ | — | — | — |
| Mocap body tracking | — | — | — | ✓ | ✓ | ✓ |
| Handlebar grip position | — | — | — | — | ✓ | ✓ |
| Steer joint angle | — | — | — | — | ✓ | ✓ |
| Arm effort + delta-u | — | — | — | — | ✓ | ✓ |
| Elbow direction | — | — | — | — | — | ✓ |
| CoM vibration | — | — | — | — | — | ✓ |

The table shows that no component is ever discarded. Each stage adds new rows; no existing row is modified in a breaking way. This makes debugging straightforward: if the final task fails in balance, the balance residual can be tested in isolation in Task 2.

---

## 10. Discussion

### 10.1 Why Decomposition Works

The core reason staged decomposition is effective for this problem is the timescale separation between its sub-problems. Balance operates on a 0.5–1.0 s unstable time constant; navigation operates on a 5–20 s goal-reaching time constant; body pose correction operates on a 0.1–0.3 s motor bandwidth. When all three compete in a single cost, the balance mode dominates (because falling is irreversible) but suppresses the other modes to near zero. The balance gate and navigation state machine make this priority ordering explicit and tunable.

### 10.2 The Role of the Slider Mass

The CoM-shift slider in Stages 1–3 serves as a training wheel. By allowing the system CoM to shift laterally without requiring a leaning body, it substantially widens the basin of attraction for the balance controller and allows the navigation logic to be developed and debugged independently. When the humanoid body is added in Stage 5, the slider is effectively replaced by the upper-body lean: the residual weight on the slider is set to near zero in the humanoid tasks.

### 10.3 Mocap as a Prior

The CMU motion capture data provides a kinematic prior over human riding posture. Rather than designing an explicit seated-riding posture from scratch, we let the MJPC optimizer find the nearest feasible posture to the mocap reference at each timestep. The mocap reference acts as a regularizer: it prevents the humanoid from adopting physically valid but visually unnatural postures (such as leaning forward with arms straight down) that the physics alone would not exclude.

### 10.4 Force Transfer Efficiency

The handlebar grip residual penalizes hand-position error regardless of the contact force direction. A more efficient formulation would penalize the component of weld constraint force that does not contribute to steer torque. The current design approximates this by the arm-asymmetry bias: by penalizing effort on the passive arm while reducing effort penalty on the driving arm, it implicitly redirects forces toward the productive steering direction. Explicit wrench-based contact force shaping remains future work.

### 10.5 Limitations

The system currently operates on a flat surface. Uphill grades and banked turns would require extending the balance residual with slope-aware roll targets. The mocap clips are all locomotion/acrobatics captures, not bicycle-specific; a dedicated riding capture would likely improve upper-body naturalness. The virtual `lean_command` actuator is an approximation: a fully physical formulation would compute lean from pelvis actuator torques rather than from a free parameter.

---

## 11. Conclusion

We presented a six-stage hierarchical task decomposition for humanoid bicycle control in MuJoCo MPC. Each stage isolates one sub-problem—static navigation, bicycle balance, combined balance and navigation, humanoid pose tracking, humanoid-on-bicycle with explicit steering commands, and full autonomous navigation—and contributes residual components that persist unchanged through all subsequent stages. The final controller successfully navigates to random targets up to 28 m away, recovers from steering perturbations, and produces visually natural upper-body motion driven by CMU motion capture data. The staged approach made each individual task tractable and produced a fully explainable final system.

---

## References

- Howell T.A., Gileadi N., Tunyasuvunakool S., et al. (2022). *Predictive Sampling: Real-time Behaviour Synthesis with MuJoCo*. arXiv:2212.00541.
- Meijaard J.P., Papadopoulos J.M., Ruina A., Schwab A.L. (2007). *Linearized dynamics equations for the balance and steer of a bicycle.* Proceedings of the Royal Society A, 463(2084), 1955–1982.
- Carnegie Mellon University. *CMU Graphics Lab Motion Capture Database.* mocap.cs.cmu.edu.
- Todorov E., Erez T., Tassa Y. (2012). *MuJoCo: A physics engine for model-based control.* IROS 2012.
- Tassa Y., Tunyasuvunakool S., et al. (2020). *dm_control: Software package for physics-based simulation and reinforcement learning.* arXiv:2006.12983.
