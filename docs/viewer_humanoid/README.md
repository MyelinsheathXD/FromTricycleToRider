# Humanoid tracking viewer (static, works from file://)

## Folder structure
    viewer_humanoid/
      index.html                 viewer (purple humanoid, green reference markers)
      convert_trajectory.ps1     .bin + .xml -> models/trajectory_data.js
      build.bat                  converts, then opens the viewer
      lib/three.min.js
      models/
        tracking2.xml
        trajectory.bin           your recording (copy it here)
        trajectory_data.js       generated

## Just view it
Unzip and double-click index.html.

## Reproduce
1. Create the folders and copy the scripts, three.min.js and tracking2.xml.
2. Copy mjpc_trajectory_20261226_203922HUmanTrack2.bin to models\trajectory.bin.
3. Double-click build.bat, or run:

       .\convert_trajectory.ps1 -BinFile models\trajectory.bin -XmlFile models\tracking2.xml

   Expected: nq=28 nv=27 nu=21 nbody=21 nmocap=16, state_size=505, frames=7731

If the task changes its markers or userdata, pass -Mocap N -UserData M.

## Change the colour
Edit BODY_COLOR near the top of the model section in index.html (0x8e44ad = purple).

## State layout for this recording (505 values)
    0 time | 1-28 qpos | ... | 353-400 mocap_pos (16x3) | 401-464 mocap_quat | 465-504 userdata
