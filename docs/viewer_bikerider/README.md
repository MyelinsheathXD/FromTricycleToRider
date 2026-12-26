# Bike rider viewer (static, works from file://)

    viewer_bikerider/
      index.html                 viewer (purple rider, bicycle in its XML colours)
      convert_trajectory.ps1     .bin + .xml -> models/trajectory_data.js
      build.bat                  converts, then opens the viewer
      lib/three.min.js
      models/
        trackbikeDyMA.xml
        trajectory.bin           your recording (copy it here)
        trajectory_data.js       generated

To view: unzip and double-click index.html.

To rebuild: copy mjpc_trajectory_20261226_213142BIkeSimple.bin to
models\trajectory.bin, then double-click build.bat or run

    .\convert_trajectory.ps1 -BinFile models\trajectory.bin -XmlFile models\trackbikeDyMA.xml

Expected: nq=38 nv=36 nu=25, state_size=658, frames=3622

The converter assumes 16 markers and 40 userdata values (-Mocap, -UserData).
Tyres and rims are drawn as rings so the spokes show; MuJoCo draws solid discs.
Rider colour: BODY_COLOR in index.html.

Reference markers are off by default: in this recording they stay near the
start point and do not travel with the bicycle.
