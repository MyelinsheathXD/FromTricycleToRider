# MuJoCo Web Viewer

A fully static, serverless 3D trajectory viewer for MuJoCo MPC simulations.  
Opens directly from `file://` in Chrome or Edge — no server, no install.

---

## Live Demo

**GitHub Pages:**  
`https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer/`

**Local (double-click):**  
`docs/viewer/index.html`

---

## What It Does

- Loads a recorded MuJoCo trajectory and plays it back in 3D in the browser
- All data is embedded in a `.js` file — no network request needed after page load
- Works on `file://` (double-click the HTML) and on GitHub Pages
- Controls: Play/Pause, scrub to any frame, speed control, camera modes, wireframe, trail

---

## File Structure

```
docs/viewer/
  index.html                  — the viewer page
  convert_trajectory.ps1      — script to convert .bin + .xml -> trajectory_data.js
  lib/
    three.min.js              — three.js r155 (vendored, no CDN needed)
  models/
    BiCycleStable1.xml        — MuJoCo model XML
    trajectory.bin            — raw recorded trajectory (binary)
    trajectory_data.js        — converted data loaded by the viewer
```

---

## Adding a New Model

### Step 1 — Record a trajectory in mjpc

Run the mjpc app, load your model, start recording from the UI.  
The binary is saved to `build/bin/Release/recordings/mjpc_trajectory_<timestamp>_<ModelName>.bin`

### Step 2 — Convert the binary

Open PowerShell in `docs/viewer/` and run:

```powershell
.\convert_trajectory.ps1 `
    -BinFile "path\to\mjpc_trajectory_TIMESTAMP_ModelName.bin" `
    -XmlFile "path\to\ModelName.xml" `
    -OutFile "models\trajectory_data.js"
```

**Example:**
```powershell
.\convert_trajectory.ps1 `
    -BinFile "..\..\build\bin\Release\recordings\mjpc_trajectory_20261226_043611BicycleStable1.bin" `
    -XmlFile "..\..\mjpc\tasks\BiCycleStable1\BiCycleStable1.xml" `
    -OutFile "models\trajectory_data.js"
```

The script prints what it found:
```
Reading XML: ...\BiCycleStable1.xml
  Joints : joint_1_1:free(7), steer_17:hinge(1), front_spin_23:hinge(1), rear_spin_12:hinge(1), com_shift_joint:slide(1)
  nq     = 11
Reading binary: ...\mjpc_trajectory_...bin
  state_size  = 87
  frame_count = 2446
Done.
  Output : models\trajectory_data.js  (153.3 KB)
```

### Step 3 — Update the geometry in index.html

The viewer renders the bicycle geometry by hand (capsules, ellipsoids, boxes) mirroring the XML.  
For a different model, update two sections in `index.html`:

**1. The scene graph** (around the `// Bicycle scene graph` comment):  
Add/remove `mkCapsule`, `mkEllipsoid`, `mkBox` calls to match your XML's geoms.

**2. The `applyFrame` function**:  
Map `qpos` indices to the right Three.js group transforms.

The qpos order in the output JS matches the XML joint order (MuJoCo body-tree traversal):
- freejoint → 7 values: `[px, py, pz, qw, qx, qy, qz]`
- hinge/slide → 1 value each
- ball → 4 values

The `applyFrame` function receives a frame index `i`.  
Access values as:
```js
const o = i * (1 + TRAJ_NQ);  // frame offset
const time = frames[o + 0];
const px   = frames[o + 1];   // qpos[0]
const py   = frames[o + 2];   // qpos[1]
// ... etc
```

### Step 4 — Open the page

Double-click `docs/viewer/index.html` in Chrome or Edge.  
Or push to GitHub and view at the GitHub Pages URL.

---

## Binary Format Reference

The `.bin` files are written by `mjpc/trajectory_recorder.h`.

```
Bytes 0-3    : int32   state_size   (number of float64 values per frame)
Bytes 4-11   : int64   frame_count
Bytes 12+    : frame_count × state_size × float64  (little-endian)
```

Each frame contains the full `mjSTATE_INTEGRATION` state in this order:

| Field           | Size       | Notes                        |
|-----------------|------------|------------------------------|
| time            | 1          | simulation time (seconds)    |
| qpos            | nq         | joint positions              |
| qvel            | nv         | joint velocities             |
| act             | na         | actuator activations         |
| warmstart       | nv         | solver warmstart             |
| ctrl            | nu         | control inputs               |
| qfrc_applied    | nv         | applied generalised forces   |
| xfrc_applied    | nbody × 6  | applied Cartesian forces     |

The converter extracts only `time + qpos` (the first `1 + nq` values) since that is all that is needed for rendering.

---

## BiCycleStable1 qpos Layout

For this specific model (`nq = 11`):

| Index | Joint            | Description                        |
|-------|------------------|------------------------------------|
| 0     | time             | simulation time                    |
| 1–3   | freejoint pos    | bicycle position x, y, z           |
| 4–7   | freejoint quat   | quaternion w, x, y, z              |
| 8     | steer_17         | fork steer angle (radians)         |
| 9     | front_spin_23    | front wheel spin (radians)         |
| 10    | rear_spin_12     | rear wheel spin (radians)          |
| 11    | com_shift_joint  | lateral CoM shifter position (m)   |

---

## Controls

| Control        | Action                        |
|----------------|-------------------------------|
| Left drag      | Orbit camera                  |
| Right drag     | Pan camera                    |
| Scroll         | Zoom                          |
| ▶ Play         | Play / pause animation        |
| ↺ Reset        | Jump to frame 0               |
| Scrubber       | Drag to any frame             |
| Speed          | 0.1× to 2× playback speed     |
| Camera         | Free / Follow / Side / Top    |
| Loop           | Toggle loop at end            |
| Wireframe      | Toggle wireframe rendering    |

---

## Troubleshooting

**Page stays on loading screen**  
The `trajectory_data.js` file is missing or failed to load. Check that  
`models/trajectory_data.js` exists next to `index.html`.

**Wrong motion / geometry looks off**  
The `applyFrame` qpos index mapping does not match the XML joint order.  
Run `convert_trajectory.ps1` and check the printed joint list, then verify  
the indices in `applyFrame` match.

**Script says "state_size mismatch"**  
The `.bin` file and `.xml` file are from different models or builds.  
Make sure you recorded the trajectory with the same XML you are converting.

**GitHub Pages not updating**  
GitHub Pages can take 1–2 minutes to deploy after a push.  
Check the Actions tab in the repo for the deployment status.
