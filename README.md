<p align="center">
  <img src="docs/assets/imageBanner.png" alt="From Tricycle to Rider" width="100%">
</p>

<h1 align="center">From Tricycle to Rider</h1>
<p align="center">
  <em>Staged Task Design for Humanoid Bicycle Control via Model Predictive Control</em><br/>
  Sunnatulla Esanov · Polish-Japanese Academy of Information Technology (PJATK)
</p>

<p align="center">
  <a href="https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/">🌐 Project Page</a> ·
  <a href="https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer/">▶ Live Viewer</a> ·
  <a href="https://youtu.be/oVxPaQ74YvQ">🎬 Demo Video</a> ·
  <a href="docs/paper/From Tricycle to Rider_ Staged Task Design for Humanoid Bicycle (1).pdf">📄 Paper PDF</a> ·
  <a href="docs/from_tricycle_to_rider.tex">📝 LaTeX Source</a>
</p>

<p align="center">
  <img src="docs/assets/paper/fig1-staged-decomposition.png" alt="Six-stage task decomposition" width="100%">
</p>

---

## About This Project

Controlling a bicycle with a full humanoid body couples three deeply entangled sub-problems:
balancing an underactuated two-wheeled vehicle, steering toward a moving goal, and animating a
23-DoF human body whose posture must both look natural and physically transfer force to the
handlebars. A single monolithic MPC cost is impractical — the state space is too large and
objectives conflict at every timestep.

This project solves it with a **curriculum of six MuJoCo MPC tasks**, each adding exactly one
new challenge while inheriting all residual components from earlier stages unchanged.

| Stage | Task | Key Challenge | Live Demo |
|:---:|---|---|:---:|
| T1 | Tricycle Target Tracking | Statically stable navigation, balance gate `exp(−12φ²)` | [▶](https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer_tricycle/) |
| T2 | Bicycle Balance | Underactuated steer–roll coupling, ±15° recovery | [▶](https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer_perturbed/) |
| T3 | Bicycle Target Tracking | Stability gate + coordinated turn lean `arctan(v²κ/g)` | [▶](https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer/) |
| T4 | Humanoid Motion Tracking | 23-DoF CMU mocap playback, 1,834 keyframes at 30 fps | [▶](https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer_humanoid/) |
| T5 | Humanoid Bike Steering Control | Yaw alignment, handlebar grip geometry, body lean | [▶](https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer_bikerider/) |
| T6 | Humanoid Bike Target Tracking | Full autonomous riding, state machine, arm asymmetry bias | [▶](https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/viewer_bikebreak/) |

### Key Technical Contributions

- **Balance gate** — `exp(−12φ²)` multiplies all navigation residuals, enforcing balance-first priority
- **Stability gate** — `clamp(1 − 0.75·I, 0.15, 1.0)` continuously scales navigation during lean
- **Coordinated turn lean** — `arctan((v²tan(δ)/L + 0.35·v·ψ̇) / g)` with low-speed assist
- **Bike-frame yaw alignment** — rotates all 16 mocap body targets to match the bicycle heading
- **Handlebar grip kinematics** — world-frame grip targets computed from steer axis rotation
- **Arm asymmetry bias** — passive arm effort penalised up to 3.5× to prevent co-contraction
- **CoM vibration suppression** — slow DC filter (α = 0.04) removes high-frequency bounce

### Citation

If you use this work, please cite:

```bibtex
@misc{esanov2025tricycletorider,
  title   = {From Tricycle to Rider: Staged Task Design
             for Humanoid Bicycle Control via MPC},
  author  = {Esanov, Sunnatulla},
  year    = {2025},
  note    = {Polish-Japanese Academy of Information Technology (PJATK).
             Built on MuJoCo MPC by Howell et al. (2022)},
  url     = {https://MyelinsheathXD.github.io/mujoco_mpc_Bicycle/}
}
```

---

<h1 align="center">
  <a href="#"><img alt="MuJoCo MPC" src="docs/assets/banner.png" width="100%"></a>
</h1>

<p>
  <a href="https://github.com/google-deepmind/mujoco_mpc/actions/workflows/build.yml?query=branch%3Amain" alt="GitHub Actions">
    <img src="https://img.shields.io/github/actions/workflow/status/google-deepmind/mujoco_mpc/build.yml?branch=main">
  </a>
  <a href="https://github.com/google-deepmind/mujoco_mpc/blob/main/LICENSE" alt="License">
    <img src="https://img.shields.io/github/license/google-deepmind/mujoco_mpc">
  </a>
</p>

**MuJoCo MPC (MJPC)** is an interactive application and software framework for
real-time predictive control with [MuJoCo](https://mujoco.org/), developed by
Google DeepMind.

MJPC allows the user to easily author and solve complex robotics tasks, and
currently supports multiple shooting-based planners. Derivative-based methods include iLQG and
Gradient Descent, while derivative-free methods include a simple yet very competitive planner
called Predictive Sampling.

- [Overview](#overview)
- [Graphical User Interface](#graphical-user-interface)
- [Installation](#installation)
  - [macOS](#macos)
  - [Ubuntu](#ubuntu)
  - [Build Issues](#build-issues)
- [Predictive Control](#predictive-control)
- [Contributing](#contributing)
- [Known Issues](#known-issues)
- [Citation](#citation)
- [Acknowledgments](#acknowledgments)
- [License and Disclaimer](#license-and-disclaimer)

## Overview

To read the paper describing this software package, please see our
[preprint](https://arxiv.org/abs/2212.00541).

For a quick video overview of MJPC, click below.

[![Video](http://img.youtube.com/vi/Bdx7DuAMB6o/hqdefault.jpg)](https://dpmd.ai/mjpc)

For a longer talk at the MIT Robotics Seminar in December 2022 describing our results, click
below.

[![2022Talk](http://img.youtube.com/vi/2xVN-qY78P4/hqdefault.jpg)](https://www.youtube.com/watch?v=2xVN-qY78P4)

A more recent, December 2023 talk at the IEEE Technical Committee on Model-Based Optimization
is available here:

[![2023Talk](https://img.youtube.com/vi/J-JO-lgaKtw/hqdefault.jpg)](https://www.youtube.com/watch?v=J-JO-lgaKtw&t=0s)

### Example tasks

Quadruped task:

[![Quadruped](http://img.youtube.com/vi/esLuwaWz4oE/hqdefault.jpg)](https://www.youtube.com/watch?v=esLuwaWz4oE)

Bimanual manipulation:

[![Bimanual](http://img.youtube.com/vi/aCNCKVThKIE/hqdefault.jpg)](https://www.youtube.com/watch?v=aCNCKVThKIE)

Rubik's cube 10-move unscramble:

[![Unscramble](http://img.youtube.com/vi/ZRRvVWV-Muk/hqdefault.jpg)](https://www.youtube.com/watch?v=ZRRvVWV-Muk)

Humanoid motion-capture tracking:

[![Tracking](http://img.youtube.com/vi/tEBVK-MO1Sw/hqdefault.jpg)](https://www.youtube.com/watch?v=tEBVK-MO1Sw)

## Graphical User Interface

For a detailed dive of the graphical user interface, see the
[MJPC GUI](docs/GUI.md) documentation.

## Installation
MJPC is tested with [Ubuntu 20.04](https://releases.ubuntu.com/focal/) and [macOS-12](https://www.apple.com/by/macos/monterey/). In principle, other versions and Windows operating system should work with MJPC, but these are not tested.

### Prerequisites
Operating system specific dependencies:

#### macOS
Install [Xcode](https://developer.apple.com/xcode/).

Install `ninja` and `zlib`:
```sh
brew install ninja zlib
```

#### Ubuntu 20.04
```sh
sudo apt-get update && sudo apt-get install cmake libgl1-mesa-dev libxinerama-dev libxcursor-dev libxrandr-dev libxi-dev ninja-build zlib1g-dev clang-12
```

### Clone MuJoCo MPC
```sh
git clone https://github.com/MyelinsheathXD/mujoco_mpc_Bicycle
```

### Build and Run MJPC GUI application
For a task-specific Windows usage guide, see [Running and controlling
MJPC](docs/RUNNING_MJPC.md).

1. Change directory:
```sh
cd mujoco_mpc_Bicycle
```

2. Create and change to build directory:
```sh
mkdir build
cd build
```

3. Configure:

The C++ dependencies, Menagerie models, and `dm_control` assets are included in
`third_party` and used by default, so configuring the project does not need to
download them. These vendored data repositories add roughly 900 MB to a fresh
checkout.

#### macOS-12
```sh
cmake .. -DCMAKE_BUILD_TYPE:STRING=Release -G Ninja -DMJPC_BUILD_GRPC_SERVICE:BOOL=ON
```

#### Ubuntu 20.04
```sh
cmake .. -DCMAKE_BUILD_TYPE:STRING=Release -G Ninja -DCMAKE_C_COMPILER:STRING=clang-12 -DCMAKE_CXX_COMPILER:STRING=clang++-12 -DMJPC_BUILD_GRPC_SERVICE:BOOL=ON
```
**Note: gRPC is a large dependency and can take 10-20 minutes to initially download.**

4. Build
```sh
cmake --build . --config=Release
```

5. Run GUI application
```sh
cd bin
./mjpc
```

Select any **Bicycle** or **Humanoid Bike** task from the Task drop-down to run the bicycle stages.

### Build and Run MJPC GUI application using VSCode
We recommend using [VSCode](https://code.visualstudio.com/) and 2 of its
extensions ([CMake Tools](https://marketplace.visualstudio.com/items?itemName=ms-vscode.cmake-tools)
and [C/C++](https://marketplace.visualstudio.com/items?itemName=ms-vscode.cpptools))
to simplify the build process.

1. Open the cloned directory `mujoco_mpc_Bicycle`.
2. Configure the project with CMake (a pop-up should appear in VSCode).
3. Set compiler to `clang-12`.
4. Select the "release" configuration for CMake Tools (VSCode otherwise
   defaults to "debug"). Configure the project, then build and run the `mjpc`
   target. This will open and run the graphical user interface.

### Build Issues
If you encounter build issues, please see the
[Github Actions configuration](https://github.com/google-deepmind/mujoco_mpc/blob/main/.github/workflows/build.yml).
This provides the exact setup we use for building MJPC for testing with Ubuntu 20.04 and macOS-12.

## Python API
We provide a simple Python API for MJPC. This API is still experimental and expects some more experience from its users.

### Prerequisites
1. Build MJPC (see instructions above).
2. Python 3.10
3. (Optionally) Create a conda environment with **Python 3.10**:
```sh
conda create -n mjpc python=3.10
conda activate mjpc
```
4. Install MuJoCo:
```sh
pip install mujoco
```

### Install API
```sh
cd python
python setup.py install
python "mujoco_mpc/agent_test.py"
```

Example scripts are found in `python/mujoco_mpc/demos`. For example from `python/`:
```sh
python mujoco_mpc/demos/agent/cartpole_gui.py
```

## Predictive Control

See the [Predictive Control](docs/OVERVIEW.md) documentation for more information.

## Contributing

See the [Contributing](docs/CONTRIBUTING.md) documentation for more information.

## Known Issues

MJPC is not production-quality software, it is a **research prototype**. There
are likely to be missing features and outright bugs. If you find any, please
report them in the [issue tracker](https://github.com/google-deepmind/mujoco_mpc/issues).

- We have not tested MJPC on Windows, but there should be no issues in principle.
- Task specification, in particular the setting of norms and their parameters in XML, is a bit clunky.
- The Gradient Descent search step requires per-task tuning.

## Citation

If you use MJPC in your work, please cite the accompanying [preprint](https://arxiv.org/abs/2212.00541):

```bibtex
@article{howell2022,
  title={{Predictive Sampling: Real-time Behaviour Synthesis with MuJoCo}},
  author={Howell, Taylor and Gileadi, Nimrod and Tunyasuvunakool, Saran and Zakka, Kevin and Erez, Tom and Tassa, Yuval},
  archivePrefix={arXiv},
  eprint={2212.00541},
  primaryClass={cs.RO},
  url={https://arxiv.org/abs/2212.00541},
  doi={10.48550/arXiv.2212.00541},
  year={2022},
  month={dec}
}
```

## Acknowledgments

The main effort required to make this repository publicly available was
undertaken by [Taylor Howell](https://thowell.github.io/) and the Google
DeepMind Robotics Simulation team.

## License and Disclaimer

All other content is Copyright 2022 DeepMind Technologies Limited and licensed
under the Apache License, Version 2.0. A copy of this license is provided in the
top-level LICENSE file in this repository. You can also obtain it from
https://www.apache.org/licenses/LICENSE-2.0.

This is not an officially supported Google product.
