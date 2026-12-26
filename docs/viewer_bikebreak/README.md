# Bike rider (break) viewer

    viewer_bikebreak/
      index.html                 viewer
      convert_trajectory.ps1     .bin + .xml -> models/trajectory_data.js
      build.bat                  drag your .bin onto it
      lib/three.min.js
      models/
        bikeDyMATarBreak.xml
        trajectory_data.js       created by build.bat

## Use
1. Unzip.
2. Drag mjpc_trajectory_20261226_221434BikeHUmBreakTarget.bin onto build.bat.
3. The viewer opens. The .bin can stay where it is.

PowerShell instead:

    .\convert_trajectory.ps1 -BinFile "C:\path\recording.bin" -XmlFile models\bikeDyMATarBreak.xml

Options: -Step 1 keeps every frame (default 2). -Mocap N -UserData M overrides
the automatic detection.

Green reference markers are off by default. If a weld is switched off during the
recording (eq_active = 0), it is listed top right under "Released".
