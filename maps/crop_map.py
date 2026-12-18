#!/usr/bin/env python
# Crop the giant 4000x4000 map (200m) down to the actual 4.2m field.
# Keeps map coordinates unchanged (origin is adjusted accordingly),
# so all existing waypoints / spawn pose / AMCL initial pose stay valid.
import re
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PGM = os.path.join(HERE, "community_map.pgm")
YAML = os.path.join(HERE, "community_map.yaml")
MARGIN_PX = 24  # ~1.2m margin around occupied content

with open(PGM, "rb") as f:
    raw = f.read()

m = re.match(rb"P5\s+(?:#[^\n]*\n)?(\d+)\s+(\d+)\s+(\d+)\s", raw)
w, h, maxval = int(m.group(1)), int(m.group(2)), int(m.group(3))
data = raw[m.end():m.end() + w * h]
assert len(data) == w * h, "pixel data size mismatch"

# Content = anything known (not 205 unknown)
KNOWN = 205
min_x, max_x, min_y, max_y = w, -1, h, -1
for y in range(h):
    row = data[y * w:(y + 1) * w]
    for x in range(w):
        if row[x] != KNOWN:
            if x < min_x: min_x = x
            if x > max_x: max_x = x
            if y < min_y: min_y = y
            if y > max_y: max_y = y

print("content bbox px: x [%d, %d] y [%d, %d]" % (min_x, max_x, min_y, max_y))

x0 = max(0, min_x - MARGIN_PX)
y0 = max(0, min_y - MARGIN_PX)
x1 = min(w, max_x + MARGIN_PX + 1)
y1 = min(h, max_y + MARGIN_PX + 1)
cw, ch = x1 - x0, y1 - y0
print("cropped size px: %d x %d" % (cw, ch))

# Build cropped PGM (keep unknown=205 inside, fill outside with 205)
out = bytearray()
out += b"P5\n# CREATOR: crop_map.py 0.05 m/pix\n%d %d\n%d\n" % (cw, ch, maxval)
for y in range(y0, y1):
    out += data[y * w + x0: y * w + x1]
with open(PGM, "wb") as f:
    f.write(bytes(out))

# Parse old yaml origin
with open(YAML) as f:
    yaml_text = f.read()
om = re.search(r"origin:\s*\[\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*\]", yaml_text)
ox, oy, oz = map(float, om.groups())
res = 0.05
nx = ox + x0 * res
ny = oy + y0 * res
print("old origin: %.3f %.3f  new origin: %.3f %.3f" % (ox, oy, nx, ny))

yaml_text = re.sub(r"origin:\s*\[[^\]]*\]", "origin: [%.6f, %.6f, %.6f]" % (nx, ny, oz), yaml_text)
# Keep same image path / resolution
with open(YAML, "w") as f:
    f.write(yaml_text)

print("done. map coords unchanged, canvas shrunk to actual field.")