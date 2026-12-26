import re

with open("bike_stand.xml", "r", encoding="utf-8") as f:
    text = f.read()

# Append target pos (6.0 1.5 0.30) to every mpos="..."
text = re.sub(r'(mpos="[^"]*)"', r'\1 6.0 1.5 0.30"', text)
# Append identity quat (1 0 0 0) to every mquat="..." if present
text = re.sub(r'(mquat="[^"]*)"', r'\1 1 0 0 0"', text)

with open("bike_stand.xml", "w", encoding="utf-8") as f:
    f.write(text)