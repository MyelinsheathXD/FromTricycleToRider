# Running and Using the MJPC GUI

This guide describes the task list currently registered in this repository.

## Build and run

From the repository root on Windows:

```powershell
cmake --build build --config Release --target mjpc --parallel 2
.\build\bin\Release\mjpc.exe
```

You can also start `mjpc.exe` with a task name:

```powershell
.\build\bin\Release\mjpc.exe --task="Bicycle Balance"
```

The task name must match the name shown in the GUI. Valid names are:

- `Humanoid Bike Target Tracking`
- `Humanoid Bike Steering Control`
- `Humanoid Motion Tracking`
- `Bicycle Target Tracking`
- `Bicycle Balance`
- `Tricycle Target Tracking`

The default startup task is `Bicycle Balance`.

## Choose and run a task

![MJPC task and parameter panel](assets/mjpc-task-selection.png)

The **Task** panel opens the model selector and task parameter controls.

1. Start MJPC.
2. Open the **Task** section in the left pane.
3. Use the **Model** dropdown to select a task.
4. Use **Reset** to return the selected model and task to its initial state.
5. Use **Enter** to start or stop the planner.
6. Use **Run** in the **Simulation** section to run or resume the physics.
7. Use **Pause** to pause the physics. Use **Reset** in the Simulation section to reset the active simulation.
8. Use **\** to enable or disable controller actions when the physics and planner should control the robot.

The separated controls are important:

- **Enter** starts/stops planning.
- **Run/Pause** starts/stops simulation.
- **\** sends or stops sending planner actions to the model.

The GUI also contains `Weights` and `Parameters` controls. Weights adjust cost-term penalties. Parameters expose task-specific residual values and ranges.

## Record and replay animations

![MJPC simulation record and replay controls](assets/mjpc-record-replay.png)

The trajectory recorder is in the **Simulation** panel.

### Record

1. Select and configure the task.
2. Start the planner and simulation if desired.
3. Press **Record**.
4. Run the behavior.
5. Press **Stop & Save**.

The recorder saves a complete MuJoCo integration-state trajectory to a binary file and starts replay automatically. By default, the file is written under the application's working directory:

```text
<working-directory>\recordings\mjpc_trajectory_<timestamp>.bin
```

From the repository root, the executable normally produces:

```text
build\bin\Release\recordings\
```

You can specify another directory with:

```powershell
.\build\bin\Release\mjpc.exe --trajectory_dir="T:\path\to\recordings"
```

### Replay

Press **Replay** and select a `.bin` file in the native file picker. Press **Stop Replay** to end replay.

The repository includes pre-recorded animations in [recordinganim/](recordinganim):

- `BicycleBalance.bin`
- `BicycleTargetTracking.bin`
- `TricycleTargetTracking.bin`
- `HumanoidMotionTracking.bin`
- `HumanoidBikeTargetTracking.bin`
- `HumanoidBikeSteeringControl.bin`

These task-name files are copies of recorded trajectories with descriptive names. The application itself generates timestamped files such as `mjpc_trajectory_20261227_000957.bin`; copying or renaming a recording does not change its contents.

For replay, the selected recording should be compatible with the currently loaded task model. A recorder file stores MuJoCo integration state and can be replayed only with a compatible state layout.

## Task parameter and control guide

Parameters marked `[default, minimum, maximum]` are sliders in the GUI. The values are task residual parameters, not the same as the cost Weights.

### Planner settings

The task XML files also configure MJPC planning:

- `agent_planner`: planner implementation; `2` selects iLQG.
- `agent_horizon`: planning horizon in seconds.
- `agent_timestep`: physics timestep used for planning rollouts.
- `sampling_representation`: representation used by sampling-based planning.
- `sampling_spline_points`: number of spline points in a sampling rollout.
- `sampling_exploration`: sampling exploration/noise amount.
- `sampling_trajectories`: number of sampled trajectories.
- `sampling_sample_width`: perturbation width in the sampling fallback.
- `sampling_control_width`: control-space perturbation width.
- `gradient_spline_points`: number of spline points for gradient/iLQG policies.
- `ilqg_num_rollouts`: number of iLQG rollouts.
- `ilqg_regularization_type`: iLQG regularization scheme.
- `ilqg_representation`: iLQG policy representation.
- `estimator`: estimator selection; `0` uses the configured/no-estimator default.

### Humanoid Motion Tracking

**Behavior:** follows the selected prerecorded CMU motion keyframe sequence.

![Humanoid Motion Tracking task in the MJPC GUI](assets/task-humanoid-motion-tracking.png)

- Use **Parameters** or the task transition controls to select a mode such as Jump, Cartwheel, Dance, Run, or Walk.
- The task interpolates the motion keyframes and tracks the humanoid mocap body positions and velocities.
- There are no dedicated bicycle or target-direction sliders in this task.
- This task is mainly autonomous: changing the transition mode changes the motion target, while the planner controls the humanoid.

### Humanoid Bike Target Tracking

**Behavior:** follows humanoid motion while riding toward and engaging targets.

![Humanoid Bike Target Tracking task in the MJPC GUI](assets/task-humanoid-bike-target-tracking.png)

Important parameters:

| Parameter | Default | Range | Effect |
|---|---:|---:|---|
| `AutoRespawn` | 1 | 0 to 1 | `>= 0.5` enables automatic target respawning; set below 0.5 to disable it |
| `SpawnDist` | 28 m | 20 to 60 m | Maximum or representative distance used when choosing a target position |
| `BikeLeanAngle` | 0 deg | -45 to 45 deg | Requested bicycle lean angle |

The target moves automatically according to the task transition logic. It is not primarily a manual direction task.

### Humanoid Bike Steering Control

**Behavior:** provides direct humanoid-bike steering, position, yaw, speed, and lean commands.

![Humanoid Bike Steering Control task in the MJPC GUI](assets/task-humanoid-bike-steering-control.png)

| Parameter | Default | Range | Effect |
|---|---:|---:|---|
| `AvgPosDeltaX` | 0 m | -10.5 to 10.5 m | Positions or offsets the humanoid/bike target in the X direction |
| `AvgPosDeltaY` | 0 m | -10.5 to 10.5 m | Positions or offsets the humanoid/bike target in the Y direction |
| `AvgPosDeltaRot` | 0 deg | -180 to 180 deg | Rotates or changes the target/bike yaw |
| `AvgVelX` | 2 m/s | -10 to 10 m/s | Requested forward velocity |
| `AvgVelY` | 0 m/s | -2 to 2 m/s | Requested lateral velocity |
| `SteerAngle` | 0 deg | -70 to 70 deg | Requested steering-wheel angle; positive/negative indicates opposite turn directions |
| `UpperBodyLean` | 0 deg | -45 to 45 deg | Lean of the upper humanoid body |
| `BikeLeanAngle` | 0 deg | -45 to 45 deg | Requested bike roll/lean angle |

This is the main manual perturbation/control task for humanoid-bike motion:

- Change `SteerAngle`, `AvgVelX`, `AvgVelY`, `UpperBodyLean`, or `BikeLeanAngle` to command direction and posture.
- Use `AvgPosDeltaX`, `AvgPosDeltaY`, and `AvgPosDeltaRot` to offset the target pose or motion reference.
- `Bicycle Balance` and `Humanoid Bike Steering Control` are the tasks intended for manual speed/direction or perturbation-style input. The remaining target tasks use internal transition logic to move or respawn targets automatically.

### Bicycle Balance

**Behavior:** holds the bicycle upright and follows a target forward speed.

![Bicycle Balance task in the MJPC GUI](assets/task-bicycle-balance.png)

| Parameter | Default | Range | Effect |
|---|---:|---:|---|
| `TargetSpeed` | 3.5 m/s | 0.5 to 8 m/s | Requested bicycle forward speed |

No target waypoint drives this task. Use the speed slider and optional external perturbation through mouse drag, torques, or forces to test balance behavior.

### Bicycle Target Tracking

**Behavior:** balances while steering toward a draggable or automatically respawning target.

![Bicycle Target Tracking task in the MJPC GUI](assets/task-bicycle-target-tracking.png)

| Parameter | Default | Range | Effect |
|---|---:|---:|---|
| `TargetSpeed` | 7 m/s | 1.5 to 28 m/s | Maximum or desired forward target speed |
| `AutoRespawn` | 1 | 0 to 1 | Enable or disable target respawning |
| `SpawnDist` | 35 m | 30 to 135 m | Distance used for spawning or replacing the target |

The target is a mocap body. It can be moved manually with the GUI/object controls. If `AutoRespawn` is enabled, the residual/transition logic moves it after the bicycle reaches or misses the target.

### Tricycle Target Tracking

**Behavior:** uses a tricycle to balance and chase an automatically moved target.

![Tricycle Target Tracking task in the MJPC GUI](assets/task-tricycle-target-tracking.png)

| Parameter | Default | Range | Effect |
|---|---:|---:|---|
| `TargetVelocity` | 1.8 m/s | 0.6 to 4 m/s | Desired pursuit speed |
| `MinTurnRadius` | 1.4 m | 0.8 to 4 m | Tightest allowed effective turn radius |
| `ArenaRadius` | 5 m | 2 to 15 m | Limit used to keep target positions in the arena |

The target can be dragged. It is respawned when reached or after prolonged close orbiting.

## Cost weights

The **Weights** section adjusts cost-term multipliers used by the active residual. Changing weights affects the planner's objective but is not usually the same as setting a task parameter.

Useful defaults:

- Reduce a weight to make that behavior less important.
- Increase a weight to make that behavior more important.
- Set `ControlEffort` to a high value to discourage large or abrupt actuations.
- Keep balance and tracking weights active unless deliberately testing a degraded controller.

## General tips

- Press **F1** for MuJoCo/MJPC viewer help.
- Use `+` and `-` to change simulation/slowdown behavior.
- Double-click a body to select it.
- Use **Ctrl + left drag** for torque.
- Use **Ctrl + right drag** for force in the XZ plane.
- Use **Ctrl + Shift + right drag** for force in the XY plane.
- Start with planner and controller stopped, set the task and parameters, reset, then use Enter and `\` before pressing Run.
