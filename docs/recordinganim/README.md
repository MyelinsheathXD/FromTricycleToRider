# Pre-recorded MJPC Animations

The `.bin` files in this directory are reusable recordings of the six registered
tasks. The filename identifies the task used for the animation:

| File | Task |
|---|---|
| `BicycleBalance.bin` | Bicycle Balance |
| `BicycleTargetTracking.bin` | Bicycle Target Tracking |
| `TricycleTargetTracking.bin` | Tricycle Target Tracking |
| `HumanoidMotionTracking.bin` | Humanoid Motion Tracking |
| `HumanoidBikeTargetTracking.bin` | Humanoid Bike Target Tracking |
| `HumanoidBikeSteeringControl.bin` | Humanoid Bike Steering Control |

## Replay a recording

1. Start MJPC and select the matching task.
2. Open **Simulation > Replay**.
3. Select the corresponding `.bin` file.
4. Use **Stop Replay** to stop playback.

When a recording is saved by the application, it is normally named
`mjpc_trajectory_<timestamp>.bin` in `build/bin/Release/recordings/`. The files
in this directory have task-specific names for documentation and organization.
Renaming a recording does not change the recorded state data.

Trajectories use the MuJoCo integration state format and must be replayed with
a compatible model/layout.
