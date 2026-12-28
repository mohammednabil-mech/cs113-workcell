#!/usr/bin/env python3
"""Tasks that use the overhead camera (start the workcell with: cell sim camera).

cell find camera [ROUNDS]   find the objects by looking, then compare with Gazebo's real positions
cell pick camera [OBJECT]   pick an object at the position that the camera sees
cell sort camera            sort all objects by the shape that the camera sees

The arm never gets a position from Gazebo here. Gazebo only sets the scene before a task and checks the result after it.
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
from cell_lib import CFG, FINGERS, OBJECTS, Unreachable
from cell_tasks import CARRY, OUT, R_MAX, R_MIN, Cell, TaskError, object_name, say

LIMIT, ANGLE_LIMIT = 0.003, 3.0          # the open fingers leave 4 mm on each side of the widest cube


class Eye(Cell):
    def __init__(self):
        super().__init__()
        self.pictures = {}
        for key, kind in (("image", Image), ("depth_image", Image), ("camera_info", CameraInfo)):
            self.create_subscription(kind, f"/camera/{key}", lambda m, k=key: self.pictures.__setitem__(k, m), 2)

    def picture(self):
        """A colour and a depth picture taken at the same moment, after this call."""
        clock = []                                       # only listened to for a moment: it comes at every physics step
        sub = self.create_subscription(Clock, "/clock", lambda m: clock.append(m.clock.sec + 1e-9 * m.clock.nanosec), 1)
        self.spin_until(lambda: len(clock) > 2, 20)
        self.destroy_subscription(sub)
        start = clock[-1] + 0.2 if clock else 0.0        # messages still under way could show the table as it was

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

    def scatter(self, apart=0.065):
        """All objects to random places and angles that the arm can reach."""
        for _ in range(50000):
            spots = []
            for _ in OBJECTS:
                r, a = random.uniform(R_MIN + 0.01, R_MAX - 0.01), random.uniform(-2.0, 0.55)
                spots.append((r * math.cos(a), r * math.sin(a)))
            if all(math.dist(p, q) > apart for i, p in enumerate(spots) for q in spots[:i]):
                break
        else:
            raise TaskError("no free places on the table")
        self.gz_place({n: (*p, OBJECTS[n]["size"][2] / 2 + 0.0005, random.uniform(-math.pi, math.pi))
                       for n, p in zip(OBJECTS, spots)})


class CameraArm(Eye):
    """An arm whose knowledge of the objects (self.poses) comes from the camera and the gripper.

    Gazebo's positions go to self.truth. They are used while the scene is set up, and to check the result at the end.
    """
    def __init__(self):
        self.truth = {}
        super().__init__()
        self.poses, self.seen, self.held = self.truth, {}, None

    def on_pose(self, name, m):
        mine, self.poses = self.poses, self.truth
        super().on_pose(name, m)
        self.poses = mine

    def photograph(self, save=None):
        """Arm aside, one picture. From now on the arm knows only what is in it."""
        self.rest()
        rgb, depth, lens = self.picture()
        self.seen = cell_vision.find(rgb, depth, *lens)
        self.poses, self.held = {}, None
        for name, o in OBJECTS.items():
            f, size = self.seen.get(name), o["size"]
            if f is None:
                self.poses[name] = (9.0, 9.0, 0.0, 0.0, 0.0)             # not seen: nowhere near the arm
                continue
            whole = f["shape"] == o["shape"] and abs(f["width"] - size[0]) < 0.004       # upright and not half hidden
            self.poses[name] = (f["x"], f["y"], f["top"] - size[2] / 2, f["yaw"], 1.0 if whole else 0.0)
        if save:
            OUT.mkdir(exist_ok=True)
            cv2.imwrite(str(OUT / save), cell_vision.draw(rgb, self.seen))

    def look(self):
        """Where the objects are now: a held one is at the gripper, for a released one the camera looks again."""
        if self.poses is self.truth:
            super().look()
        elif self.held:
            size = OBJECTS[self.held]["size"]
            self.joints()
            gap = self.q[FINGERS[0]] + self.q[FINGERS[1]]
            if abs(gap - size[0]) < 0.004:
                (x, y, z), _ = cl.fk(self.joints())
                self.poses[self.held] = (x, y, z - cl.grasp_height(size) + size[2] / 2, 0.0, 1.0)
            elif gap > size[0]:
                self.photograph()

    def graspable(self, name):
        if self.poses is not self.truth:
            if name not in self.seen:
                return "the camera does not see it"
            if self.poses[name][4] < 0.5:
                return "it is not standing upright, or something hides part of it"
        return super().graspable(name)

    def pick(self, name, lift=CARRY):
        self.held = name
        super().pick(name, lift)

    def ask_gazebo(self):
        """The task is over: switch to the real positions, to check the result."""
        self.poses = self.truth
        self.look()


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


def pick(c, args):
    """Pick an object at the position that the camera sees."""
    name = object_name(args)
    c.bring_back([name])                                 # still setting the scene, with Gazebo
    if math.dist(c.poses[name][:2], cl.home_xy(name)) < 0.004:
        c.scatter(0.08)
        say("  all objects were moved to random places")
    c.photograph("camera_pick.png")
    if name not in c.seen:
        raise TaskError(f"{name}: the camera does not see it")
    f = c.seen[name]
    off, _, _ = compare(name, f, c.truth[name])
    say(f"  the camera sees {name} at x={f['x']:+.3f} y={f['y']:+.3f} ({1000 * off:.1f} mm from Gazebo's position)")
    c.to_bin(name)
    c.ask_gazebo()
    if not cl.in_bin(*c.poses[name][:2]):
        raise TaskError(f"the camera saw {name} in the bin, but it is not there")
    return f"{name} was found by the camera, {1000 * off:.1f} mm off, and is in the bin"


def sort(c, args):
    """Sort all objects by the shape that the camera sees: boxes to one side of the bin, round parts to the other."""
    c.set_barrier("parked")
    c.scatter(0.08)
    say("  all objects were moved to random places")
    c.photograph("camera_sort_before.png")
    missing = [n for n in OBJECTS if n not in c.seen]
    if missing:
        raise TaskError(f"the camera does not see: {', '.join(missing)}")
    seen = c.seen
    for name, f in seen.items():
        off, _, _ = compare(name, f, c.truth[name])
        say(f"  {name:<16} looks like a {cell_vision.SHAPES[f['shape']]:<9} {1000 * f['width']:.0f} mm wide, "
            f"at x={f['x']:+.3f} y={f['y']:+.3f} ({1000 * off:.1f} mm from Gazebo's position)")
    boxes = [n for n in seen if seen[n]["shape"] == "box"]
    plan = []                                            # everything is decided before the arm moves
    for names, side in ((boxes, "right"), ([n for n in seen if n not in boxes], "left")):
        by_size = sorted(names, key=lambda n: -seen[n]["width"] ** 2 * seen[n]["top"])
        slots = list(reversed(cl.slots(side)))
        if len(names) > len(slots):
            raise TaskError(f"{len(names)} objects for {len(slots)} places on the {side} side")
        plan += zip(by_size, slots)
    for name, slot in plan:
        c.pick(name)
        c.put_in_bin(name, slot)
    c.photograph("camera_sort_after.png")
    middle = CFG["bin"]["centre"][0]

    def wrong():
        return [n for n in OBJECTS if not cl.in_bin(*c.poses[n][:2])
                or (c.poses[n][0] > middle) != (OBJECTS[n]["shape"] == "box")]
    by_eye = wrong()
    c.ask_gazebo()
    if by_eye or wrong():
        raise TaskError(f"on the wrong side: {', '.join(by_eye) or 'none'} (camera), {', '.join(wrong()) or 'none'} (Gazebo)")
    return f"{len(boxes)} boxes and {len(seen) - len(boxes)} round parts are on their own sides, checked by camera and by Gazebo"


def main():
    task, args = (sys.argv[1:2] or ["find"])[0], sys.argv[2:]
    if task in ("pick", "sort"):
        return arm_task({"pick": pick, "sort": sort}[task], args)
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


def arm_task(function, args):
    rclpy.init()
    c = CameraArm()
    try:
        c.connect()
        say(f"\n[camera] {function.__name__}: {function.__doc__}")
        say(f"  DONE: {function(c, args)}")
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
