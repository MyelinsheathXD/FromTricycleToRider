<p align="center">
  <img src="docs/assets/imageBanner.png" alt="From Tricycle to Rider" width="100%">
</p>

<h1 align="center">From Tricycle to Rider</h1>
<p align="center">
  <em>Staged Task Design for Humanoid Bicycle Control via Model Predictive Control</em><br/>
  Sunnatulla Esanov · Polish-Japanese Academy of Information Technology (PJATK)
</p>

<p align="center">
  <a href="https://MyelinsheathXD.github.io/FromTricycleToRider/">🌐 Project Page</a> ·
  <a href="https://youtu.be/oVxPaQ74YvQ">🎬 Demo Video</a> ·
  <a href="https://doi.org/10.5281/zenodo.25680858">📦 Zenodo</a> ·
  <a href="docs/paper/From Tricycle to Rider_ Staged Task Design for Humanoid Bicycle (1).pdf">📄 Paper PDF</a> ·
  <a href="docs/from_tricycle_to_rider.tex">📝 LaTeX Source</a> ·
  <a href="docs/READMEMujocoMPC.md">⚙️ MuJoCo MPC Docs</a>
</p>

<p align="center">
  <img src="docs/assets/paper/fig1-staged-decomposition.png" alt="Six-stage task decomposition" width="100%">
</p>

---

## About

Controlling a bicycle with a full humanoid body couples three deeply entangled sub-problems:
balancing an underactuated two-wheeled vehicle, steering toward a moving goal, and animating a
23-DoF human body whose posture must both look natural and physically transfer force to the
handlebars. A single monolithic MPC cost is impractical — the state space is too large and
objectives conflict at every timestep.

This project solves it with a **curriculum of six MuJoCo MPC tasks**, each adding exactly one
new challenge while inheriting all residual components from earlier stages unchanged.

---

## Live Browser Demos

No install required — each viewer runs MuJoCo WASM + three.js directly in your browser.

| Stage | Task | Live Viewer |
|:---:|---|:---:|
| T1 | Tricycle Target Tracking | [▶ Open](https://MyelinsheathXD.github.io/FromTricycleToRider/viewer_tricycle/) |
| T2 | Bicycle Balance | [▶ Open](https://MyelinsheathXD.github.io/FromTricycleToRider/viewer_perturbed/) |
| T3 | Bicycle Target Tracking | [▶ Open](https://MyelinsheathXD.github.io/FromTricycleToRider/viewer/) |
| T4 | Humanoid Motion Tracking | [▶ Open](https://MyelinsheathXD.github.io/FromTricycleToRider/viewer_humanoid/) |
| T5 | Humanoid Bike Steering Control | [▶ Open](https://MyelinsheathXD.github.io/FromTricycleToRider/viewer_bikerider/) |
| T6 | Humanoid Bike Target Tracking | [▶ Open](https://MyelinsheathXD.github.io/FromTricycleToRider/viewer_bikebreak/) |

---

## Six-Stage Curriculum

<table>
<tr>
<td width="50%">

### T1 — Tricycle Target Tracking
Validates navigation logic on a **statically stable** tricycle before introducing instability.
Establishes the balance gate `exp(−12φ²)` that zeroes all navigation residuals when the chassis leans,
and an anti-orbit timer that respawns stuck targets after 2.5 s of circling.

**New:** goal displacement · heading error · pure-pursuit steering · balance gate

</td>
<td width="50%">
<img src="docs/assets/task-tricycle-target-tracking.png" alt="T1 Tricycle Target Tracking"/>
</td>
</tr>
<tr>
<td width="50%">
<img src="docs/assets/task-bicycle-balance.png" alt="T2 Bicycle Balance"/>
</td>
<td width="50%">

### T2 — Bicycle Balance
Strips navigation entirely to isolate the hardest physical challenge: keeping a riderless bicycle
upright at 2–4 m/s where the unstable roll mode has a time constant of 1–2 s. The residual encodes
the nominal counter-steer relationship `δ − 1.8φ` — the MPC discovers the correct trajectory through
sampling. Recovers from perturbations up to **±15° of roll**.

**New:** steer–roll alignment · fork tilt coupling · CoM slider

</td>
</tr>
<tr>
<td width="50%">

### T3 — Bicycle Target Tracking
First task where balance and navigation coexist on the unstable bicycle. A continuous
**stability gate** `clamp(1 − 0.75·I, 0.15, 1.0)` scales all navigation objectives — near the
stability margin it suppresses navigation to 15%. Coordinated turn lean `arctan(v²κ/g)` prevents
skidding. A carrot lookahead point up to 16 m smooths the approach.

**New:** stability gate · coordinated lean · carrot pursuit

</td>
<td width="50%">
<img src="docs/assets/task-bicycle-target-tracking.png" alt="T3 Bicycle Target Tracking"/>
</td>
</tr>
<tr>
<td width="50%">
<img src="docs/assets/task-humanoid-motion-tracking.png" alt="T4 Humanoid Motion Tracking"/>
</td>
<td width="50%">

### T4 — Humanoid Motion Tracking
Establishes the mocap playback pipeline in isolation. The 23-DoF humanoid tracks **18 CMU mocap
clips** (1,834 keyframes at 30 fps). Frames are linearly interpolated for smooth time-varying
references. The pelvis XY position is anchored at each cycle boundary so the reference never
drifts away from the simulated body.

**New:** mocap body tracking · keyframe interpolation · root anchoring

</td>
</tr>
<tr>
<td width="50%">

### T5 — Humanoid Bike Steering Control
First task with the humanoid on the bicycle. Three new geometric mechanisms fuse the human pose
with the moving bicycle: **bike-frame yaw alignment** rotates all 16 mocap targets to match the
bicycle heading; **upper-body lateral lean** rotates head, elbows and shoulders around a
seat-height pivot; **handlebar grip kinematics** computes world-frame grip targets from the steer
axis, creating a physical force channel from arms to handlebars.

**New:** yaw alignment · body lean · grip geometry · virtual steer/lean actuators

</td>
<td width="50%">
<img src="docs/assets/task-humanoid-bike-steering-control.png" alt="T5 Humanoid Bike Steering Control"/>
</td>
</tr>
<tr>
<td width="50%">
<img src="docs/assets/task-humanoid-bike-target-tracking.png" alt="T6 Humanoid Bike Target Tracking"/>
</td>
<td width="50%">

### T6 — Humanoid Bike Target Tracking
Full autonomous system. A four-state navigation machine (Startup → Turn → Align → Approach)
computes steering and lean in real time — no external commands. Max steer decreases from 42° at
1.2 m/s to 12° at 4.2 m/s. **Arm asymmetry bias** penalises the passive arm up to 3.5× during
turns. A slow DC velocity filter (α = 0.04) suppresses high-frequency CoM vibration. Navigates
to random targets up to **28 m away**.

**New:** nav state machine · arm asymmetry · delta-u penalty · CoM vibration suppression

</td>
</tr>
</table>

---

## Mathematical Control Logic

<p align="center">
  <img src="docs/assets/paper/fig2-control-logic.png" alt="Mathematical control logic and physics formulation" width="100%">
</p>

Four interconnected mechanisms govern the system:

| Panel | Mechanism | Formula |
|---|---|---|
| A | Stability gate | `σ = clamp(1 − 0.75·I, 0.15, 1.0)` where `I = \|φ\|/0.34 + \|φ̇\|/1.35` |
| B | Coordinated turn lean | `φ_target = arctan(a_lat / g)`, `a_lat = v²tan(δ)/L + 0.35·v·ψ̇` |
| C | Pure-pursuit curvature | `κ = 2·sin(ψ_err) / max(d, 0.6)`, `δ_target = −arctan(L·κ)` |
| D | Arm asymmetry + smoothness | `w_effort^passive = 1 + max(0, ±steer_bias)·2.5` + Δu penalty |

---

## Simulation Captures

<p align="center">
  <img src="docs/assets/paper/fig3a-stage1-tricycle.png" alt="Stage 1 tricycle" width="49%"/>
  <img src="docs/assets/paper/fig3b-stage2-bike-balance.png" alt="Stage 2 bicycle balance" width="49%"/>
</p>
<p align="center">
  <em>T1 — Tricycle platform &nbsp;&nbsp;|&nbsp;&nbsp; T2 — Riderless bicycle balance</em>
</p>

<p align="center">
  <img src="docs/assets/paper/fig3c-stage2-steer-alignment.png" alt="Stage 2 steer alignment top-down" width="49%"/>
  <img src="docs/assets/paper/fig3d-stage3-bike-target-tracking.png" alt="Stage 3 bicycle target tracking" width="49%"/>
</p>
<p align="center">
  <em>T2 — Top-down steer alignment &nbsp;&nbsp;|&nbsp;&nbsp; T3 — Bicycle target tracking with carrot point</em>
</p>

<p align="center">
  <img src="docs/assets/paper/fig3e-stage4-mocap-tracking.png" alt="Stage 4 humanoid mocap" width="49%"/>
  <img src="docs/assets/paper/fig3f-stage5-seated-steering.png" alt="Stage 5 seated steering" width="49%"/>
</p>
<p align="center">
  <em>T4 — Humanoid CMU mocap tracking &nbsp;&nbsp;|&nbsp;&nbsp; T5 — Seated humanoid with handlebar grip</em>
</p>

<p align="center">
  <img src="docs/assets/paper/fig3g-stage6-dynamic-lean.png" alt="Stage 6 dynamic lean" width="49%"/>
  <img src="docs/assets/paper/fig3h-stage6-target-riding.png" alt="Stage 6 autonomous target riding" width="49%"/>
</p>
<p align="center">
  <em>T6 — Coordinated turn lean (rear view) &nbsp;&nbsp;|&nbsp;&nbsp; T6 — Full autonomous riding to target</em>
</p>

---

## Residual Transfer Matrix

Each residual component from an earlier task is inherited unchanged by all later tasks that need it.
No component is ever discarded — if the final task fails in balance, Stage 2 can be run in isolation to debug it.

| Residual Component | T1 | T2 | T3 | T4 | T5 | T6 |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| Frame roll + roll rate | ✅ | ✅ | ✅ | — | ✅ | ✅ |
| Pendulum CoM angle + rate | ✅ | ✅ | ✅ | — | — | — |
| Bike-body roll error | — | — | — | — | ✅ | ✅ |
| Forward velocity | ✅ | ✅ | ✅ | — | ✅ | ✅ |
| Heading / curvature | ✅ | — | ✅ | — | — | ✅ |
| Target XY position | ✅ | — | ✅ | — | — | ✅ |
| CoM slider | ✅ | ✅ | ✅ | — | — | — |
| Mocap body tracking | — | — | — | ✅ | ✅ | ✅ |
| Handlebar grip position | — | — | — | — | ✅ | ✅ |
| Steer joint angle | — | — | — | — | ✅ | ✅ |
| Arm effort + Δu penalty | — | — | — | — | ✅ | ✅ |
| Elbow direction (asymmetry) | — | — | — | — | — | ✅ |
| CoM vibration suppression | — | — | — | — | — | ✅ |

---

## Key Technical Contributions

- **Balance gate** — `exp(−12φ²)` multiplies all navigation residuals, enforcing balance-first priority
- **Stability gate** — `clamp(1 − 0.75·I, 0.15, 1.0)` continuously scales navigation during lean
- **Coordinated turn lean** — `arctan((v²tan(δ)/L + 0.35·v·ψ̇) / g)` with low-speed assist
- **Bike-frame yaw alignment** — rotates all 16 mocap body targets to match bicycle heading
- **Handlebar grip kinematics** — world-frame grip targets computed from steer axis rotation
- **Arm asymmetry bias** — passive arm effort penalised up to 3.5× to prevent co-contraction
- **CoM vibration suppression** — slow DC filter (α = 0.04) removes high-frequency bounce
- **Velocity-dependent steering** — max steer linearly decreases from 42° at 1.2 m/s → 12° at 4.2 m/s

---

## Citation

**Zenodo:** [https://doi.org/10.5281/zenodo.25680858](https://doi.org/10.5281/zenodo.25680858)

```bibtex
@software{esanov2026tricycletorider,
  author    = {Esanov, Sunnatulla},
  title     = {From Tricycle to Rider: Staged Task Design for
               Humanoid Bicycle Control},
  year      = {2026},
  publisher = {Zenodo},
  doi       = {10.5281/zenodo.25680858},
  url       = {https://doi.org/10.5281/zenodo.25680858},
  note      = {Polish-Japanese Academy of Information Technology (PJATK).
               Built on MuJoCo MPC by Howell et al. (2022)}
}
```

---

## Installation & MuJoCo MPC

This project extends **MuJoCo MPC (MJPC)** by Google DeepMind. For full build instructions,
platform-specific setup, Python API, and GUI documentation see:

### 👉 [docs/READMEMujocoMPC.md](docs/READMEMujocoMPC.md)

Quick start:

```sh
git clone https://github.com/MyelinsheathXD/FromTricycleToRider
cd FromTricycleToRider
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -G Ninja -DMJPC_BUILD_GRPC_SERVICE=ON
cmake --build . --config=Release
cd bin && ./mjpc
```

Then select any **Bicycle** or **Humanoid Bike** task from the Task drop-down in the GUI.

| Task name in GUI | Stage |
|---|:---:|
| `Tricycle Target Tracking` | T1 |
| `Bicycle Balance` | T2 |
| `Bicycle Target Tracking` | T3 |
| `Humanoid Motion Tracking` | T4 |
| `Humanoid Bike Steering Control` | T5 |
| `Humanoid Bike Target Tracking` | T6 |

---

## License

Bicycle tasks — Sunnatulla Esanov (PJATK) 2025.  
MuJoCo MPC base — Copyright 2022 DeepMind Technologies Limited, licensed under Apache 2.0.  
See [LICENSE](LICENSE) for details.
