import glob, re

for path in glob.glob("keyframes/*.xml"):
    with open(path, "r") as f:
        text = f.read()

    def pad_qvel(match):
        vals = match.group(1).split()
        if len(vals) == 30:
            # Insert 6 zero velocities for bike_root after the 27 humanoid qvel values
            new_vals = vals[:27] + ["0", "0", "0", "0", "0", "0"] + vals[27:]
            return f'qvel="{" ".join(new_vals)}"'
        return match.group(0)

    def pad_ctrl(match):
        vals = match.group(1).split()
        if len(vals) == 22:
            # Append 0 for the new rear_wheel_motor actuator
            new_vals = vals + ["0"]
            return f'ctrl="{" ".join(new_vals)}"'
        return match.group(0)

    updated = re.sub(r'qvel="([^"]+)"', pad_qvel, text)
    updated = re.sub(r'ctrl="([^"]+)"', pad_ctrl, updated)

    with open(path, "w") as f:
        f.write(updated)