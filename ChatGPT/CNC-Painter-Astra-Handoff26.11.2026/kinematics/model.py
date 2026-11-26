"""CNC painter kinematics. Millimeters, degrees, table-top-centered STEP axes."""
from dataclasses import dataclass
from math import atan2, acos, cos, sin, hypot, radians, degrees, isfinite

# Projected shaft centers in the exported pose. Machine X/Z = STEP X/Z minus datum.
DATUM = (124.2196566, 136.6138903, 15.3954056)
S = (-213.594, 26.15)
E = (-153.2632459, 135.9572233)
W = (-67.1972426, 172.0909067)
BORE_Y = -12.6857757

def heading(a, b):
    return degrees(atan2(b[1]-a[1], b[0]-a[0]))

def distance(a, b):
    return hypot(b[0]-a[0], b[1]-a[1])

def rotate(vector, angle):
    x, y = vector
    c, s = cos(radians(angle)), sin(radians(angle))
    return (c*x - s*y, s*x + c*y)

def advance(point, vector, angle):
    dx, dz = rotate(vector, angle)
    return point[0]+dx, point[1]+dz

L1, L2 = distance(S, E), distance(E, W)
CAD_SHOULDER = heading(S, E)
CAD_FOREARM = heading(E, W)
CAD_JOINTS = (CAD_SHOULDER, CAD_FOREARM-CAD_SHOULDER, -CAD_FOREARM)

@dataclass(frozen=True)
class Tool:
    """Tip displacement from bore center at shaft height, in exported orientation.
    pitch_zero is elevation of spray at that orientation, measured from +X.
    Assumes the spray direction lies in the XZ plane.
    """
    dx: float
    dy: float
    dz: float
    pitch_zero: float

def forward(joints, tool):
    shoulder, elbow, wrist = joints
    forearm = shoulder + elbow
    holder = forearm + wrist
    e = advance(S, (L1, 0), shoulder)
    w = advance(e, (L2, 0), forearm)
    x, z = advance(w, (tool.dx, tool.dz), holder)
    return (x, BORE_Y + tool.dy, z), holder + tool.pitch_zero

def inverse(point, pitch, tool, pitch_window=None):
    """Return both geometric IK branches (degrees), or [] if infeasible."""
    x, y, z = point
    if not all(isfinite(v) for v in (*point, pitch)):
        raise ValueError("Finite point and pitch required")
    if pitch_window and not pitch_window[0] <= pitch <= pitch_window[1]:
        return []
    if abs(y - BORE_Y - tool.dy) > 1e-6:
        return []
    holder = pitch - tool.pitch_zero
    wx, wz = advance((x-S[0], z-S[1]), (-tool.dx, -tool.dz), holder)
    c = (wx*wx + wz*wz - L1*L1 - L2*L2)/(2*L1*L2)
    if abs(c) > 1 + 1e-12:
        return []
    bend = acos(max(-1, min(1, c)))
    solutions = []
    for elbow in ([bend] if abs(sin(bend)) < 1e-10 else [bend, -bend]):
        shoulder = degrees(atan2(wz, wx) - atan2(L2*sin(elbow), L1+L2*cos(elbow)))
        elbow = degrees(elbow)
        solutions.append((shoulder, elbow, holder-shoulder-elbow))
    return solutions

def table_to_machine(point, table_angle):
    """Positive table angle rotates +X toward +Y viewed from above."""
    x, y = rotate(point[:2], table_angle)
    return x, y, point[2]

if __name__ == "__main__":
    bore = Tool(0, 0, 0, -90)  # demonstration with a downward bore-axis arrow
    print("Lengths (mm):", L1, L2)
    print("Exported joints (deg):", CAD_JOINTS)
    print("Bore reference and illustrative pitch:", forward(CAD_JOINTS, bore))
