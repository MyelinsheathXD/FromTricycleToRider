# TriCycle trajectory viewer (static, works from file://)

## Folder structure
    viewer_tricycle/
      index.html                  viewer (builds the model from the XML)
      convert_trajectory.ps1      .bin + .xml -> models/trajectory_data.js
      build.bat                   runs the converter and opens the viewer
      README.md
      lib/
        three.min.js              three.js r155
      models/
        task.xml                  top-level model (has the mocap target)
        TriCycleMoveCenterA.xml   included by task.xml
        trajectory.bin            your recording (copy it here)
        trajectory_data.js        generated

## Just view it
Unzip and double-click index.html.

## Reproduce from scratch
1. Create the folders above, for example under docs\viewer_tricycle.
2. Put index.html, convert_trajectory.ps1 and build.bat in the root.
3. Copy three.min.js into lib\ (from your existing docs\viewer\lib).
4. Copy task.xml and TriCycleMoveCenterA.xml into models\.
5. Record in mjpc, then copy the .bin to models\trajectory.bin.
   mjpc_trajectory_20261226_193353TriCycle.bin -> trajectory.bin
6. Double-click build.bat, or run in PowerShell:

       .\convert_trajectory.ps1 -BinFile models\trajectory.bin -XmlFile models\task.xml

   Expected output:
       Model : nq=13 nv=12 nu=3 nbody=12 nmocap=1
       Bin   : state_size=132 frames=24117
       Done  : ...trajectory_data.js (2413 frames kept)

   A warning that ../common.xml was not found is harmless here.
   -Step 1 keeps every frame (default 10 = 100 samples per second).

## Another model
Replace the XML files and the .bin, then run the converter with the new top-level XML.
No HTML editing needed for: capsule, cylinder, box, sphere, ellipsoid geoms;
free, hinge, slide, ball joints; mocap bodies.

Not supported: mesh and hfield geoms, <default> classes, materials, replicate,
frame elements, joint ref offsets, orientations given as axisangle/xyaxes/zaxis.

## State layout
    time, qpos, qvel, act, warmstart, ctrl, qfrc_applied, xfrc_applied,
    eq_active, mocap_pos, mocap_quat
For this model mocap_pos starts at index 125 of 132.

## qpos (13)
    0-6  free joint (x y z, qw qx qy qz)
    7    rear_spin_12
    8    steer_17
    9    front_spin_23
    10   left_training_spin
    11   right_training_spin
    12   com_shift_joint

## Controls
Drag = orbit, right drag = pan, scroll = zoom, Space = play/pause.
