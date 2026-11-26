"""Slice an STL into a synchronized rotary paint path (mesh and distances in mm)."""

import argparse
import math
import os
from pathlib import Path
import re
import runpy

import numpy as np

KINEMATICS = Path(__file__).with_name("model.py")
if not KINEMATICS.is_file():
    KINEMATICS = (
        Path(__file__).resolve().parents[2]
        / "ChatGPT/CNC-Painter-Astra-Handoff26.11.2026/kinematics/model.py"
    )
model = runpy.run_path(str(KINEMATICS))
JOINTS = ("shoulder", "elbow", "wrist", "table_rotation")


def load_stl(path):
    data = path.read_bytes()
    if len(data) >= 84:
        count = int.from_bytes(data[80:84], "little")
        if len(data) == 84 + count * 50:
            records = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
            triangles = np.frombuffer(data, dtype=records, count=count, offset=84)["vertices"].astype(float)
        else:
            triangles = read_ascii_stl(data)
    else:
        triangles = read_ascii_stl(data)
    if not len(triangles) or not np.isfinite(triangles).all():
        raise ValueError("The STL needs at least one finite triangle")
    return triangles


def read_ascii_stl(data):
    vertices = re.findall(rb"(?im)^\s*vertex[ \t]+(\S+)[ \t]+(\S+)[ \t]+(\S+)", data)
    if not vertices or len(vertices) % 3:
        raise ValueError("Could not read STL triangles")
    return np.asarray(vertices, dtype=float).reshape(-1, 3, 3)


def demo_cylinder():
    """35 mm radius cylinder centered 8 mm off-axis, 130 mm above the table."""
    angles = np.linspace(0, math.tau, 96, endpoint=False)
    bottom = np.column_stack((8 + 35 * np.cos(angles), 35 * np.sin(angles), np.zeros(len(angles))))
    top = bottom + (0, 0, 130)
    next_bottom, next_top = np.roll(bottom, -1, axis=0), np.roll(top, -1, axis=0)
    return np.concatenate((
        np.stack((bottom, next_bottom, top), axis=1),
        np.stack((top, next_bottom, next_top), axis=1),
        np.stack((np.broadcast_to((8, 0, 0), bottom.shape), next_bottom, bottom), axis=1),
        np.stack((np.broadcast_to((8, 0, 130), top.shape), top, next_top), axis=1),
    ))


def table_to_mesh(vector, table_angle):
    x, y, z = vector
    c, s = math.cos(table_angle), math.sin(table_angle)
    return np.array((c*x + s*y, -s*x + c*y, z))


class PaintSurface:
    def __init__(self, triangles):
        self.vertices = triangles[:, 0]
        self.edge_a = triangles[:, 1] - self.vertices
        self.edge_b = triangles[:, 2] - self.vertices
        self.radius = float(np.max(np.linalg.norm(triangles[..., :2], axis=-1)))

    def first_hit(self, origin, direction, angle):
        """First positive two-sided ray intersection, in millimeters."""
        local_origin = table_to_mesh(origin, angle)
        local_direction = table_to_mesh(direction, angle)
        cross = np.cross(local_direction, self.edge_b)
        determinant = np.einsum("ij,ij->i", self.edge_a, cross)
        facing = np.abs(determinant) > 1e-9
        if not facing.any():
            return None
        offset = local_origin - self.vertices[facing]
        divisor = determinant[facing]
        u = np.einsum("ij,ij->i", offset, cross[facing]) / divisor
        q = np.cross(offset, self.edge_a[facing])
        v = np.einsum("ij,j->i", q, local_direction) / divisor
        distance = np.einsum("ij,ij->i", self.edge_b[facing], q) / divisor
        hit = (u >= -1e-8) & (v >= -1e-8) & (u + v <= 1.0 + 1e-8) & (distance > 1e-8)
        return float(distance[hit].min()) if hit.any() else None


def unwrap_near(angles, previous):
    return previous + (angles - previous + math.pi) % math.tau - math.pi


def make_spiral(surface, tool, start, end, rise, standoff, pitch, step, rpm, max_error):
    direction = np.array((math.cos(pitch), 0, math.sin(pitch)))
    tool_y = model["BORE_Y"] + tool.dy
    # Use a fixed point on the ray far enough toward the arm to precede the mesh.
    ray_x = -surface.radius - standoff - 10
    previous = np.zeros(3)
    revolution_count = (end - start) / rise
    total_angle = revolution_count * math.tau
    count = max(1, math.ceil(total_angle / step))
    rows = []
    for angle in np.linspace(0, total_angle, count + 1):
        height = start + rise * angle / math.tau
        # Height defines where the ray crosses the table's X=0 plane.
        origin = np.array((ray_x, tool_y, height + ray_x * math.tan(pitch)))
        hit = surface.first_hit(origin, direction, angle)
        where = f"table {math.degrees(angle):.1f}°, nominal height {height:.1f} mm"
        if hit is None:
            raise ValueError(f"No surface hit at {where}. Adjust the mounting offset or height range.")
        tip = origin + (hit - standoff) * direction
        solutions = model["inverse"](tip, math.degrees(pitch), tool)
        if not solutions:
            raise ValueError(f"No reachable nozzle pose at {where}. Adjust distance, pitch or height.")
        candidates = [unwrap_near(np.radians(np.array(angles) - model["CAD_JOINTS"]), previous)
                      for angles in solutions]
        previous = min(candidates, key=lambda angles: np.linalg.norm(angles - previous))
        rows.append((*previous, angle))

    joints = np.array(rows)
    step_angle = np.diff(joints[:, 3])
    # Simulation limit is 1 rad/s. Reserve headroom for following the shape.
    rate = min(rpm * math.tau / 60, 0.8)
    arm_per_table_rad = np.max(np.abs(np.diff(joints[:, :3], axis=0)) / step_angle[:, None])
    if arm_per_table_rad > 0:
        rate = min(rate, 0.8 / arm_per_table_rad)
    times = np.insert(np.cumsum(step_angle / rate), 0, 0.0)

    worst_error = 0.0
    # Check interpolated tip poses as well as the exact geometry samples.
    for begin, finish in zip(joints[:-1], joints[1:]):
        for fraction in (0.25, 0.50, 0.75):
            pose = begin + fraction * (finish - begin)
            tip, actual_pitch = model["forward"](model["CAD_JOINTS"] + np.degrees(pose[:3]), tool)
            a = math.radians(actual_pitch)
            measured = surface.first_hit(tip, (math.cos(a), 0, math.sin(a)), pose[3])
            if measured is None:
                raise ValueError(f"Spray misses between waypoints at {math.degrees(pose[3]):.1f}°")
            worst_error = max(worst_error, abs(standoff - measured))
    if worst_error > max_error:
        raise ValueError(f"Intermediate standoff error is {worst_error:.2f} mm. Reduce --step-deg or use a smoother pass.")
    return joints, times, worst_error


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo", action="store_true", help="Use a virtual off-center cylinder")
    source.add_argument("--stl", type=Path, help="Figurine STL in mm, with XY already aligned to table zero")
    parser.add_argument("--xy-mm", nargs=2, type=float, default=(0, 0), metavar=("X", "Y"),
                        help="Shift the mesh on the table after placing its lowest point at Z=0")
    parser.add_argument("--tool", nargs=4, type=float, metavar=("DX", "DY", "DZ", "PITCH_ZERO"),
                        help="Measured tip offset from the CAD bore in mm and spray elevation at CAD zero in degrees")
    parser.add_argument("--start-mm", type=float, default=85.0)
    parser.add_argument("--end-mm", type=float, default=90.0)
    parser.add_argument("--rise-mm", type=float, default=5.0)
    parser.add_argument("--distance-mm", type=float, default=40.0)
    parser.add_argument("--pitch-deg", type=float, default=0.0)
    parser.add_argument("--step-deg", type=float, default=3.0)
    parser.add_argument("--rpm", type=float, default=3.0)
    parser.add_argument("--error-mm", type=float, default=0.5)
    parser.add_argument("--domain", type=int, help="ROS domain shown in the RobotPainterCNC session log")
    parser.add_argument("--offline", action="store_true", help="Check the path without connecting to MoveIt")
    parser.add_argument("--execute", action="store_true", help="Execute using the simulated controller")
    args = parser.parse_args()
    if args.offline and args.execute:
        parser.error("--offline and --execute cannot be combined")
    if args.stl and args.tool is None:
        parser.error("--stl requires --tool DX DY DZ PITCH_ZERO")
    numbers = (args.start_mm, args.end_mm, args.rise_mm, args.distance_mm, args.pitch_deg,
               args.step_deg, args.rpm, args.error_mm, *args.xy_mm, *(args.tool or ()))
    if not all(math.isfinite(value) for value in numbers):
        parser.error("Geometry settings must be finite")
    if (not 0 <= args.start_mm < args.end_mm or min(args.rise_mm, args.distance_mm, args.rpm, args.error_mm) <= 0
            or not 0 < args.step_deg <= 10 or not -25 <= args.pitch_deg <= 25):
        parser.error("Require increasing nonnegative heights, positive rise/distance/RPM/error, step ≤10°, and pitch ±25°")
    return args


def main():
    args = parse_args()
    tool = model["Tool"](*(args.tool or (0.0, 0.0, 0.0, 0.0)))
    triangles = load_stl(args.stl) if args.stl else demo_cylinder()
    triangles += (*args.xy_mm, -triangles[..., 2].min())
    surface = PaintSurface(triangles)
    joints, times, error = make_spiral(
        surface, tool, args.start_mm, args.end_mm, args.rise_mm, args.distance_mm,
        math.radians(args.pitch_deg), math.radians(args.step_deg), args.rpm, args.error_mm)
    print(f"{len(times)} waypoints, {times[-1]:.1f} s, {math.degrees(joints[-1, 3]):.1f}° of table rotation")
    print(f"Worst sampled standoff error: {error:.3f} mm", flush=True)
    if not args.offline:
        if args.domain is not None:
            os.environ["ROS_DOMAIN_ID"] = str(args.domain)
        os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
        from moveit_link import send_to_moveit
        send_to_moveit(JOINTS, joints, times, triangles, args.execute)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as error:
        raise SystemExit(str(error))
