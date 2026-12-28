"""Shared parts of the CS-113 workcell: configuration, kinematics and collision-checked paths (no ROS here).

Frame: origin on the table top under the waist axis, x forward, y left, z up (metres, radians).
The tool always points straight down while it works, so a tool pose is (x, y, z, phi), where phi is the
direction in which the two fingers open and close.
"""
import math
from pathlib import Path

import numpy as np
import yaml


def _config():
    here = Path(__file__).resolve().parent
    local = here.parent / "config" / "workcell.yaml"
    if not local.exists():                       # installed without --symlink-install
        local = here.parent.parent / "share" / "cs113_workcell" / "config" / "workcell.yaml"
    return yaml.safe_load(local.read_text(encoding="utf-8"))


CFG = _config()
TABLE_H = CFG["table"]["height"]
OBJECTS = CFG["objects"]
BOXES = [n for n, o in OBJECTS.items() if o["shape"] == "box"]
ROUND = [n for n in OBJECTS if n not in BOXES]

# ---------------------------------------------------------------- arm (URDF of cs113_arm_description)
ARM = ["waist_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "wrist_roll_joint"]
FINGERS = ["left_finger_joint", "right_finger_joint"]
SHOULDER_Z, UPPER, FORE, TOOL = 0.24, 0.1907, 0.1404, 0.100
LIMITS = np.radians([[-180, 180], [-30, 110], [-10, 90], [-90, 90], [-180, 180]])
MAX_SPEED = np.array([3.0, 1.4, 1.4, 3.5, 5.0])  # rad/s used by the tasks; at most 86 % of the motor limits
MAX_TOOL_SPEED = 0.50                           # m/s, free moves
SLOW = 0.45                                     # share of these speeds near an object: going down to grip or to release
OPEN, SQUEEZE = 0.024, 0.003                    # per finger: open position, how far past the surface to close


class Unreachable(ValueError):
    pass


def ik(x, y, z, phi, near=None):
    """Joint angles with the tool pointing straight down at (x, y, z), fingers opening along phi."""
    r, dz = math.hypot(x, y), z + TOOL - SHOULDER_Z
    c = (r * r + dz * dz - UPPER ** 2 - FORE ** 2) / (2 * UPPER * FORE)
    if not -1 <= c <= 1:
        raise Unreachable(f"({x:.3f}, {y:.3f}, {z:.3f}) is outside the arm's reach")
    elbow = math.acos(c)
    shoulder = math.atan2(r, dz) - math.atan2(FORE * math.sin(elbow), UPPER + FORE * c)
    waist = math.atan2(y, x)
    roll = waist + math.pi / 2 - phi
    # the two fingers are alike, so half a turn of the wrist gives the same grasp: take the nearest one
    roll -= math.pi * round((roll - (0.0 if near is None else near)) / math.pi)
    q = np.array([waist, shoulder, elbow, math.pi - shoulder - elbow, roll])
    if np.any(q < LIMITS[:, 0] - 1e-9) or np.any(q > LIMITS[:, 1] + 1e-9):
        raise Unreachable(f"({x:.3f}, {y:.3f}, {z:.3f}) needs a joint angle beyond its limit")
    return q


def fk(q):
    """Tool point and tilt from vertical-down (rad)."""
    pitch = q[1] + q[2] + q[3]
    r = UPPER * math.sin(q[1]) + FORE * math.sin(q[1] + q[2]) + TOOL * math.sin(pitch)
    z = SHOULDER_Z + UPPER * math.cos(q[1]) + FORE * math.cos(q[1] + q[2]) + TOOL * math.cos(pitch)
    return np.array([r * math.cos(q[0]), r * math.sin(q[0]), z]), abs(math.pi - pitch)


# ---------------------------------------------------------------- paths
def straight(a, b, near):
    """Joint path that moves the tool on a straight line from pose a to pose b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(2, int(np.linalg.norm(b[:3] - a[:3]) / 0.004), int(abs(b[3] - a[3]) / 0.05))
    out = []
    for s in np.linspace(0, 1, n + 1):
        q = ik(*(a + s * (b - a)), near)
        near = q[4]
        out.append(q)
    return np.array(out)


def swing(q_a, q_b, z=None):
    """Joint path around the waist: radius, height and wrist roll change evenly, the tool stays vertical.

    z: optional height for the whole swing (both ends must already be at it).
    """
    (pa, _), (pb, _) = fk(q_a), fk(q_b)
    ra, rb = math.hypot(*pa[:2]), math.hypot(*pb[:2])
    n = max(2, int(max(abs(q_b[0] - q_a[0]), abs(q_b[4] - q_a[4])) / 0.03), int(abs(rb - ra) / 0.004))
    out = []
    for s in np.linspace(0, 1, n + 1):
        waist, roll = q_a[0] + s * (q_b[0] - q_a[0]), q_a[4] + s * (q_b[4] - q_a[4])
        r, h = ra + s * (rb - ra), pa[2] + s * (pb[2] - pa[2]) if z is None else z
        q = ik(r * math.cos(waist), r * math.sin(waist), h, 0.0)
        q[4] = roll
        out.append(q)
    return np.array(out)


def timed(path, speed=1.0):
    """Give a joint path a smooth start and stop. Returns times, positions, velocities."""
    path = np.asarray(path, float)
    tool = np.array([fk(q)[0] for q in path])
    d = np.diff(path, axis=0)
    # time each small step needs at full speed, used as the path parameter
    need = np.maximum(np.max(np.abs(d) / MAX_SPEED, axis=1),
                      np.linalg.norm(np.diff(tool, axis=0), axis=1) / MAX_TOOL_SPEED) + 1e-6
    u = np.concatenate([[0], np.cumsum(need)])
    total = max(0.6, 1.875 * u[-1] / speed)     # 1.875 = peak / mean speed of the quintic
    n = max(4, int(total / 0.04))
    t = np.linspace(0, 1, n + 1)
    s = (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5) * u[-1]
    pos = np.array([np.interp(s, u, path[:, j]) for j in range(path.shape[1])]).T
    vel = np.gradient(pos, total / n, axis=0)
    vel[0] = vel[-1] = 0
    return t * total, pos, vel


# ---------------------------------------------------------------- clearance to a box-shaped barrier
def arm_spheres(q, held_radius=0.0):
    """Spheres (x, y, z, radius) that cover the moving arm, its motors, the gripper and a held object."""
    c, s = math.cos(q[0]), math.sin(q[0])

    def at(r, side, z):
        return (r * c - side * s, r * s + side * c, z)

    def line(p, q_, radius, n):
        return [(*(np.array(p) + (np.array(q_) - np.array(p)) * k / n), radius) for k in range(n + 1)]
    r1, z1 = UPPER * math.sin(q[1]), SHOULDER_Z + UPPER * math.cos(q[1])
    r2, z2 = r1 + FORE * math.sin(q[1] + q[2]), z1 + FORE * math.cos(q[1] + q[2])
    zt = z2 - TOOL                                         # tool point, straight below the wrist
    out = line(at(0, 0, SHOULDER_Z), at(r1, 0, z1), 0.036, 8)
    out += line(at(r1, 0, z1), at(r1, -0.10, z1), 0.032, 5)            # elbow motor sticks out to the right
    out += line(at(r1, 0, z1), at(r2, 0, z2), 0.028, 7) + line(at(r2, 0, z2), at(r2, -0.055, z2), 0.022, 3)
    out += line(at(r2, 0, zt + 0.035), at(r2, 0, z2), 0.060, 4)         # wrist, palm and gripper servo
    out += line(at(r2, 0, zt - 0.005), at(r2, 0, zt + 0.035), max(0.044, held_radius), 4)
    return np.array(out)


def clearance(path, box, held_radius=0.0):
    """Smallest gap between the arm and a box along a joint path (negative = collision).

    box: (centre xyz, full size xyz, yaw)
    """
    centre, size, yaw = box
    c, s = math.cos(yaw), math.sin(yaw)
    best = math.inf
    for q in path:
        sph = arm_spheres(q, held_radius)
        d = sph[:, :3] - centre
        local = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]])
        over = np.abs(local) - np.asarray(size) / 2
        dist = np.linalg.norm(np.maximum(over, 0), axis=1) + np.minimum(over.max(axis=1), 0)
        best = min(best, float((dist - sph[:, 3]).min()))
    return best


# ---------------------------------------------------------------- grasping
def grasp_height(size):
    """Tool height above the object's base: deep on the object, tips clear of the table, palm clear of the top."""
    return max(0.024, size[2] - 0.020)


def finger_directions(name, yaw):
    """Directions in which the gripper can close on this object."""
    if OBJECTS[name]["shape"] == "box":
        return [yaw, yaw + math.pi / 2]
    return [k * math.pi / 8 for k in range(8)]


def finger_gap(x, y, phi, others):
    """Smallest gap between the open fingers at (x, y) and the other objects [(x, y, radius), ...]."""
    best = 0.2
    for side in (-1, 1):
        for along in (-0.010, 0.0, 0.010):
            fx = x + side * 0.032 * math.cos(phi) - along * math.sin(phi)
            fy = y + side * 0.032 * math.sin(phi) + along * math.cos(phi)
            for ox, oy, r in others:
                best = min(best, math.hypot(fx - ox, fy - oy) - r - 0.009)
    return best


def footprint(name):
    o = OBJECTS[name]
    return math.hypot(o["size"][0], o["size"][1]) / 2 if o["shape"] == "box" else o["size"][0] / 2


def home_xy(name):
    r, a = OBJECTS[name]["home"]
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


def in_bin(x, y):
    b = CFG["bin"]
    return (abs(x - b["centre"][0]) <= b["inner"][0] / 2 + b["wall"]
            and abs(y - b["centre"][1]) <= b["inner"][1] / 2 + b["wall"])


def slots(side):
    """Bin slots on one side of the divider: 'right' (+x, boxes) or 'left' (-x, round parts)."""
    b = CFG["bin"]
    sign = 1 if side == "right" else -1
    return [(b["centre"][0] + sign * x, b["centre"][1]) for x in b["slots_x"]]
