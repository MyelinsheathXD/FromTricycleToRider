import glob
import re

for path in glob.glob("keyframes/*.xml"):
  with open(path, "r", encoding="utf-8") as f:
    content = f.read()

  def pad_attr(match):
    attr_name = match.group(1)
    values = match.group(2).strip().split()
    expected = 31 if attr_name == "qpos" else 30
    if len(values) == expected - 3:
      values.extend(["0", "0", "0"])
    return f'{attr_name}="{" ".join(values)}"'

  updated = re.sub(r'\b(qpos|qvel)="([^"]+)"', pad_attr, content)

  with open(path, "w", encoding="utf-8") as f:
    f.write(updated)
  print(f"Updated: {path}")