"""Find the workcell's objects in one colour picture and one depth picture (no ROS, no Gazebo here).

Known beforehand: where the camera, the bin and the parked barrier are, and which colour each object has. Everything else
is measured: position, height, size, shape and angle.

Frame of the results: origin on the table top under the waist axis, x forward, y left, z up (metres, radians).
"""
import math

import cv2
import numpy as np

from cell_lib import CFG, OBJECTS

CAMERA = CFG["camera"]["position"]
LOW, HIGH = 0.006, 0.080                 # heights above the table where an object can be (m)
ARM_RADIUS = 0.15                        # nothing is searched this close to the waist axis: that is the arm's base
HUE_TOLERANCE = 9                        # OpenCV hue units (1 unit = 2 degrees)
MIN_SATURATION = 0.25                    # leaves out grey metal and white plastic
BIN_BRIGHTNESS = 0.70                    # inside the bin: leaves out its own dull blue
MIN_PIXELS = 150
BALL_BEND = 14.0                         # 1/m, half of what a ball of 36 mm has
SHAPES = {"box": "box", "cylinder": "cylinder", "sphere": "ball"}


def table_points(depth, fx, fy, cx, cy):
    """Turn every pixel into a point (x, y, z) in the table frame. Picture: up = +x, left = +y, camera looks down."""
    rows, cols = np.indices(depth.shape, dtype=np.float32)
    x = CAMERA[0] - (rows + 0.5 - cy) / fy * depth
    y = CAMERA[1] - (cols + 0.5 - cx) / fx * depth
    return np.dstack([x, y, CAMERA[2] - depth])


def near_barrier(x, y):
    """The parked barrier is as yellow as the yellow cube, so its place is left out."""
    (px, py, _), (sx, sy, _) = CFG["barrier"]["parked"], CFG["barrier"]["size"]
    return (np.abs(x - px) < sx / 2 + 0.01) & (np.abs(y - py) < sy / 2 + 0.01)


def in_bin(x, y):
    b = CFG["bin"]
    (bx, by), (ix, iy), w = b["centre"], b["inner"], b["wall"] + 0.004
    return (np.abs(x - bx) < ix / 2 + w) & (np.abs(y - by) < iy / 2 + w)


def fit_ball(p):
    """Least-squares sphere: centre and radius."""
    middle = p.mean(axis=0)                              # keeps the numbers small
    q = p - middle
    s, *_ = np.linalg.lstsq(np.column_stack([2 * q, np.ones(len(q))]), (q ** 2).sum(axis=1), rcond=None)
    return s[:3] + middle, math.sqrt(max(s[3] + s[:3] @ s[:3], 0))


def measure(p):
    """Shape, centre, top height, width and angle from the points of one object."""
    high = p[p[:, 2] > np.percentile(p[:, 2], 95) - 0.004]
    from_middle = np.linalg.norm(p[:, :2] - np.median(high[:, :2], axis=0), axis=1)
    cap = from_middle < 0.012
    # height = highest - bend * distance^2. A flat top has bend 0, a ball of radius R has 1 / 2R. Uses the whole top, so
    # that the noise of single pixels averages out.
    slope = np.polyfit(from_middle[cap] ** 2, p[cap, 2], 1)[0]
    if -slope > BALL_BEND:
        centre, radius = fit_ball(p)
        return {"shape": "sphere", "x": centre[0], "y": centre[1], "top": centre[2] + radius, "width": 2 * radius, "yaw": 0.0}
    top = float(np.median(p[cap, 2]))
    face = p[p[:, 2] > top - 0.003]
    (x, y), (a, b), _ = rect = cv2.minAreaRect((1000 * face[:, :2]).astype(np.float32))     # millimetres
    corners = cv2.boxPoints(rect)
    edge = corners[1] - corners[0]
    yaw = (math.atan2(edge[1], edge[0]) + math.pi / 4) % (math.pi / 2) - math.pi / 4         # a square repeats every 90 deg
    hull = cv2.contourArea(cv2.convexHull((1000 * face[:, :2]).astype(np.float32)))
    if hull / (a * b) > 0.88:                            # a square fills its rectangle, a circle only 79 % of it
        return {"shape": "box", "x": x / 1000, "y": y / 1000, "top": top, "width": (a + b) / 2000, "yaw": yaw}
    (x, y), radius = cv2.minEnclosingCircle((1000 * face[:, :2]).astype(np.float32))
    return {"shape": "cylinder", "x": x / 1000, "y": y / 1000, "top": top, "width": radius / 500, "yaw": 0.0}


def find(rgb, depth, fx, fy, cx, cy):
    """Returns {name: {shape, x, y, top, width, yaw, outline}} for every object that is seen."""
    depth = cv2.medianBlur(np.where(np.isfinite(depth), depth, 0).astype(np.float32), 5)     # evens out the depth noise
    points = table_points(depth, fx, fy, cx, cy)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    t = CFG["table"]
    x, y, z = points[..., 0], points[..., 1], points[..., 2]
    raised = ((z > LOW) & (z < HIGH) & (np.hypot(x, y) > ARM_RADIUS) & (hsv[..., 1] > 255 * MIN_SATURATION)
              & ~near_barrier(x, y) & (~in_bin(x, y) | (hsv[..., 2] > 255 * BIN_BRIGHTNESS))
              & (np.abs(x - t["centre"][0]) < t["size"][0] / 2) & (np.abs(y - t["centre"][1]) < t["size"][1] / 2))
    names = list(OBJECTS)
    away = np.abs(hsv[..., 0].astype(int)[..., None] - [CFG["camera"]["hues"][n] for n in names])
    away = np.minimum(away, 180 - away)                  # hue is a circle
    nearest = np.where(raised & (away.min(axis=2) <= HUE_TOLERANCE), away.argmin(axis=2), -1)
    found = {}
    for i, name in enumerate(names):
        mask = (nearest == i).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if count < 2:
            continue
        best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if stats[best, cv2.CC_STAT_AREA] < MIN_PIXELS:
            continue
        blob = labels == best
        outline = cv2.findContours(blob.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0][0]
        found[name] = {**measure(points[blob].astype(float)), "outline": outline}
    return found


def draw(rgb, found):
    """The camera's picture with the outline, name and position of every object that was found (BGR, for cv2.imwrite)."""
    out = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    width, height, top = 152, 38, 22                     # the labels stand above the table's edge, so they cover nothing
    order = sorted(found, key=lambda n: cv2.boundingRect(found[n]["outline"])[0])
    for i, name in enumerate(order):
        f, left = found[name], 8 + i * (width + 6)
        u, v, w, _ = cv2.boundingRect(f["outline"])
        cv2.drawContours(out, [f["outline"]], -1, (255, 255, 255), 2)
        cv2.line(out, (left + width // 2, top + height), (u + w // 2, v), (255, 255, 255), 1, cv2.LINE_AA)
        cv2.rectangle(out, (left, top), (left + width, top + height), (255, 255, 255), -1)
        for k, text in enumerate((name.replace("_", " "), f"x {100 * f['x']:+.1f}  y {100 * f['y']:+.1f} cm")):
            cv2.putText(out, text, (left + 6, top + 15 + 16 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (20, 20, 20), 1, cv2.LINE_AA)
    return out
