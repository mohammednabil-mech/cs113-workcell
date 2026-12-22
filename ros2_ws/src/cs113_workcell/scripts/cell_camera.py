#!/usr/bin/env python3
"""cell find camera [ROUNDS]: find the objects by looking, then compare with Gazebo's real positions.

The camera program never gets a position from Gazebo. Gazebo's positions are only used afterwards, to measure the error.
"""
import csv
import math
import random
import subprocess
import sys

import cv2
import numpy as np
import rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image

import cell_lib as cl
import cell_vision
from cell_lib import OBJECTS, Unreachable
from cell_tasks import OUT, R_MAX, R_MIN, Cell, TaskError, say

LIMIT, ANGLE_LIMIT = 0.003, 3.0          # the open fingers leave 4 mm on each side of the widest cube


class Eye(Cell):
    def __init__(self):
        super().__init__()
        self.pictures, self.clock = {}, []
        self.create_subscription(Clock, "/clock", lambda m: self.clock.append(m.clock.sec + 1e-9 * m.clock.nanosec), 1)
        for key, kind in (("image", Image), ("depth_image", Image), ("camera_info", CameraInfo)):
            self.create_subscription(kind, f"/camera/{key}", lambda m, k=key: self.pictures.__setitem__(k, m), 2)

    def picture(self):
        """A colour and a depth picture taken at the same moment, after this call."""
        self.clock.clear()
        self.spin_until(lambda: len(self.clock) > 2, 20)
        start = self.clock[-1] + 0.2 if self.clock else 0.0      # messages still under way could show the table as it was

        def ready():
            p = self.pictures
            if len(p) < 3:
                return False
            a, b = (p[k].header.stamp.sec + 1e-9 * p[k].header.stamp.nanosec for k in ("image", "depth_image"))
            return a == b and a > start
        if not self.spin_until(ready, 60):
            raise TaskError("No picture from the camera. Start the workcell with it: cell sim camera")
        image, depth, k = (self.pictures[n] for n in ("image", "depth_image", "camera_info"))
        rgb = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)[:, :3 * image.width]
        metres = np.frombuffer(depth.data, np.float32).reshape(depth.height, depth.width)
        return rgb.reshape(image.height, image.width, 3), metres, (k.k[0], k.k[4], k.k[2], k.k[5])

    def scatter(self):
        """All objects to random places and angles that the arm can reach."""
        for _ in range(5000):
            spots = []
            for _ in OBJECTS:
                r, a = random.uniform(R_MIN + 0.01, R_MAX - 0.01), random.uniform(-2.0, 0.55)
                spots.append((r * math.cos(a), r * math.sin(a)))
            if all(math.dist(p, q) > 0.065 for i, p in enumerate(spots) for q in spots[:i]):
                break
        else:
            raise TaskError("no free places on the table")
        self.gz_place({n: (*p, OBJECTS[n]["size"][2] / 2 + 0.0005, random.uniform(-math.pi, math.pi))
                       for n, p in zip(OBJECTS, spots)})


def compare(name, seen, real):
    """Errors of one object: distance on the table (m), height of the top (m), angle (deg, boxes only)."""
    x, y, z, yaw, _ = real
    size = OBJECTS[name]["size"]
    turn = math.degrees((seen["yaw"] - yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4) if OBJECTS[name]["shape"] == "box" else None
    return math.dist((seen["x"], seen["y"]), (x, y)), seen["top"] - z - size[2] / 2, turn


def look(c, number, rows):
    rgb, depth, lens = c.picture()
    found = cell_vision.find(rgb, depth, *lens)          # by looking only
    c.look()                                             # now ask Gazebo, to check the answer
    say(f"  {'object':<16}{'camera x, y (cm)':>18}{'Gazebo x, y (cm)':>18}{'error':>9}{'angle error':>13}  shape seen")
    problems = []
    for name, real in c.poses.items():
        gazebo = f"{100 * real[0]:+7.2f} {100 * real[1]:+7.2f}"
        if name not in found:
            say(f"  {name:<16}{'not seen':>18}{gazebo:>18}")
            problems.append(f"{name} was not seen")
            rows.append([number, name, "", "", f"{real[0]:.5f}", f"{real[1]:.5f}", "", "", "", ""])
            continue
        f = found[name]
        off, height, turn = compare(name, f, real)
        say(f"  {name:<16}{100 * f['x']:>+10.2f} {100 * f['y']:>+7.2f}{gazebo:>18}{1000 * off:>6.1f} mm"
            f"{'-' if turn is None else f'{abs(turn):.1f} deg':>13}  {cell_vision.SHAPES[f['shape']]}")
        rows.append([number, name, f"{f['x']:.5f}", f"{f['y']:.5f}", f"{real[0]:.5f}", f"{real[1]:.5f}", f"{1000 * off:.2f}",
                     f"{1000 * height:.2f}", "" if turn is None else f"{turn:.2f}", f["shape"]])
        if off > LIMIT:
            problems.append(f"{name} is {1000 * off:.1f} mm off")
        if turn is not None and abs(turn) > ANGLE_LIMIT:
            problems.append(f"{name} is {abs(turn):.1f} deg off")
        if f["shape"] != OBJECTS[name]["shape"]:
            problems.append(f"{name} looked like a {cell_vision.SHAPES[f['shape']]}")
    OUT.mkdir(exist_ok=True)
    cv2.imwrite(str(OUT / "camera_find.png"), cell_vision.draw(rgb, found))
    return problems


def run(c, rounds):
    c.rest()                                             # the arm stands up, out of the camera's view
    rows, problems = [], []
    for number in range(1, max(rounds, 1) + 1):
        if rounds:
            c.scatter()
            say(f"\n  round {number} of {rounds}: all objects moved to random places")
        problems += look(c, number, rows)
    if rounds:
        c.reset()
    with open(OUT / "camera_accuracy.csv", "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([["round", "object", "camera_x_m", "camera_y_m", "gazebo_x_m", "gazebo_y_m", "error_mm",
                                  "height_error_mm", "angle_error_deg", "shape_seen"]] + rows)
    say(f"\n  picture: {OUT / 'camera_find.png'}\n  data:    {OUT / 'camera_accuracy.csv'}")
    errors = [float(r[6]) for r in rows if r[6]]
    if problems:
        raise TaskError(f"{len(errors)} of {len(rows)} found; " + ", ".join(problems))
    return f"{len(errors)} of {len(rows)} found, error {np.mean(errors):.1f} mm on average, {max(errors):.1f} mm at most"


def main():
    args = sys.argv[1:]
    if len(args) > 1 or (args and not (args[0].isdigit() and 1 <= int(args[0]) <= 100)):
        say("Use: cell find camera [ROUNDS]   (ROUNDS: 1 to 100 random layouts; without it, the objects stay where they are)")
        return 2
    rclpy.init()
    c = Eye()
    try:
        c.connect()
        say("\n[camera] find: Find every object by looking, then compare with Gazebo.")
        say(f"  DONE: {run(c, int(args[0]) if args else 0)}")
        return 0
    except (TaskError, Unreachable, OSError, subprocess.TimeoutExpired) as error:
        say(f"  FAILED: {error}")
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        c.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
