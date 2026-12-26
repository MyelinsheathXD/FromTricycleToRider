import re

path = r"keyframes/bike_stand.xml"

with open(path, "r", encoding="utf-8") as f:
    text = f.read()

text = re.sub(r'(mpos="[^"]*)"', r'\1 6.0 1.5 0.30"', text)
text = re.sub(r'(mquat="[^"]*)"', r'\1 1 0 0 0"', text)

with open(path, "w", encoding="utf-8") as f:
    f.write(text)