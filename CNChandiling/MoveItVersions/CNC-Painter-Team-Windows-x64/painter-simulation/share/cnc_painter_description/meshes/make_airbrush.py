"""Writes airbrush.stl: the airbrush shown in RViz.

Millimetres, like the other meshes. The origin is on the wrist axis, x points along
the airbrush to its tip, z is up. Run this again after changing a size below.
"""
import math
from pathlib import Path
import struct

DIAMETER = 12.0
TIP = 78.0  # From the wrist axis to the tip of the needle.
REAR = 0.0  # The handle is cut off at the wrist axis. painter.urdf has the collision cylinder: change both together.
# The lowest part, the air valve, ends 28 mm below the top of the body.
# painter.urdf has a collision cylinder for it: change both together.
LOWEST = 28.0 - DIAMETER / 2  # Below the centre line.
SEGMENTS = 40


def lathe(profile, origin, along, side, up):
    """Triangles of the surface made by turning (distance along the axis, radius) points round the axis."""
    def point(distance, radius, step):
        angle = 2 * math.pi * step / SEGMENTS
        return tuple(origin[i] + along[i] * distance + radius * (side[i] * math.cos(angle) + up[i] * math.sin(angle))
                     for i in range(3))

    triangles = []
    for (d0, r0), (d1, r1) in zip(profile, profile[1:]):
        for step in range(SEGMENTS):
            a, b = point(d0, r0, step), point(d1, r1, step)
            c, d = point(d1, r1, step + 1), point(d0, r0, step + 1)
            if r1 > 0:
                triangles.append((a, c, b))
            if r0 > 0:
                triangles.append((a, d, c))
    return triangles


X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
R = DIAMETER / 2
parts = [
    # Body, nozzle cap and needle, turned round the airbrush's own axis.
    lathe([(-REAR, 0), (-REAR, R), (46, R), (48, R - 0.8), (50, R - 0.8),
           (60, 3.6), (66, 3.0), (72, 1.3), (TIP - 1.5, 0.9), (TIP, 0.35), (TIP, 0)], (0, 0, 0), X, Y, Z),
    # Paint cup on top, in front of the trigger.
    lathe([(R - 1.5, 0), (R - 1.5, 3.0), (R + 4, 3.0), (R + 11, 9.5), (R + 22, 9.5), (R + 23, 8.6), (R + 23, 0)],
          (40, 0, 0), Z, X, Y),
    # Trigger.
    lathe([(R - 1.5, 0), (R - 1.5, 1.6), (R + 5, 1.6), (R + 5, 3.4), (R + 6.6, 3.4), (R + 6.6, 0)], (18, 0, 0), Z, X, Y),
    # Air valve and hose connector underneath.
    lathe([(R - 1.5, 0), (R - 1.5, 3.6), (LOWEST - 8, 3.6), (LOWEST - 8, 2.4), (LOWEST, 2.4), (LOWEST, 0)],
          (18, 0, 0), (0, 0, -1), X, (0, -1, 0)),
]


def normal(a, b, c):
    u, v = [b[i] - a[i] for i in range(3)], [c[i] - a[i] for i in range(3)]
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    length = math.sqrt(sum(value * value for value in n)) or 1.0
    return tuple(value / length for value in n)


triangles = []
for part in parts:
    # Six times the enclosed volume: negative means the surface faces inward.
    volume = sum(a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])
                 for a, b, c in part)
    triangles += part if volume > 0 else [(a, c, b) for a, b, c in part]

target = Path(__file__).with_name("airbrush.stl")
with open(target, "wb") as stl:
    stl.write(b"CNC painter airbrush".ljust(80, b" "))
    stl.write(struct.pack("<I", len(triangles)))
    for a, b, c in triangles:
        stl.write(struct.pack("<12fH", *normal(a, b, c), *a, *b, *c, 0))
xs = [p[0] for t in triangles for p in t]
ys = [p[1] for t in triangles for p in t]
zs = [p[2] for t in triangles for p in t]
print(f"{target.name}: {len(triangles)} triangles, x {min(xs):.1f}..{max(xs):.1f}, y {min(ys):.1f}..{max(ys):.1f}, z {min(zs):.1f}..{max(zs):.1f} mm")
