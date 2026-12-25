#!/usr/bin/env python3
"""The ten workcell tasks of the CS-113 arm. Run them through cell.sh ("cell help" lists them)."""
import csv
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint

import cell_lib as cl
from cell_lib import ARM, BOXES, CFG, FINGERS, OBJECTS, OPEN, ROUND, SLOW, SQUEEZE, TABLE_H, Unreachable

WORLD = "/world/cs113_workcell"
OUT = Path.home() / "cs113_workcell_results"
CARRY = 0.14                             # tool height while moving things around (m)
READY = (0.26, 0.0, CARRY)
BIN_PHI = math.pi / 2                    # in the bin the fingers open along its short side
STACK = ["cube_red", "cube_orange", "cube_yellow"]
R_MIN, R_MAX = CFG["reach"]


class TaskError(RuntimeError):
    pass


def say(text=""):
    print(text, flush=True)


class Cell(Node):
    def __init__(self):
        super().__init__("cs113_cell_tasks")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.q, self.effort, self.stamp, self.samples = {}, {}, 0.0, 0
        self.poses, self.pose_count = {}, dict.fromkeys(OBJECTS, 0)
        self.barrier_hits, self.recorder = 0, None
        self.create_subscription(JointState, "/joint_states", self.on_joints, 50)
        for name in OBJECTS:
            self.create_subscription(Odometry, f"/model/{name}/odometry", lambda m, n=name: self.on_pose(n, m), 5)
        self.create_subscription(Contacts, "/contacts/barrier", self.on_barrier, 10)
        self.barrier_pub = self.create_publisher(
            Float64MultiArray, "/workcell/barrier", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # ------------------------------------------------------------ what the cell knows
    def on_joints(self, m):
        self.q.update(zip(m.name, m.position))
        self.effort.update(zip(m.name, m.effort))
        self.stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.samples += 1
        if self.recorder is not None and all(j in self.q for j in ARM):
            self.recorder.append((self.stamp, [self.q[j] for j in ARM + FINGERS]))

    def on_pose(self, name, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y ** 2 + o.z ** 2))
        up = 1 - 2 * (o.x ** 2 + o.y ** 2)              # 1 = standing upright
        self.poses[name] = (p.x, p.y, p.z - TABLE_H, yaw, up)
        self.pose_count[name] += 1

    def on_barrier(self, m):
        self.barrier_hits += sum("cs113_arm" in c.collision1.name + c.collision2.name
                                 or any(n in c.collision1.name + c.collision2.name for n in OBJECTS)
                                 for c in m.contacts)

    def spin_until(self, condition, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if condition():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return condition()

    def connect(self):
        ready = (self.arm.wait_for_server(timeout_sec=40) and self.grip.wait_for_server(timeout_sec=20)
                 and self.spin_until(lambda: len(self.poses) == len(OBJECTS)
                                     and all(j in self.q for j in ARM + FINGERS), 20))
        if not ready:
            raise TaskError("The workcell is not running (or is paused). Start it in another terminal: cell sim")
        self.look()

    def look(self):
        """Wait for a fresh position of every object."""
        before = dict(self.pose_count)
        if not self.spin_until(lambda: all(self.pose_count[n] >= before[n] + 2 for n in OBJECTS), 20):
            raise TaskError("No new object positions from Gazebo. Is the simulation paused?")

    def joints(self):
        n = self.samples
        self.spin_until(lambda: self.samples >= n + 2, 5)
        return np.array([self.q[j] for j in ARM])

    def settle(self):
        """Wait until the arm and the fingers stand still (at most 1 s of simulated time)."""
        end, last = self.stamp + 1.0, None
        while self.stamp < end:
            self.joints()
            now = np.array([self.q[j] for j in ARM + FINGERS])
            if last is not None and np.abs(now - last).max() < 3e-5:
                return
            last = now

    # ------------------------------------------------------------ motion
    def send(self, client, names, times, pos, vel, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        for t, p, v in zip(times, pos, vel):
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(x) for x in p], velocities=[float(x) for x in v],
                time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=20)
        handle = sent.result() if sent.done() else None
        if handle is None or not handle.accepted:
            raise TaskError(f"{label}: the controller did not accept the motion")
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done, timeout_sec=20 * times[-1] + 60)
        if not done.done():
            handle.cancel_goal_async()
            raise TaskError(f"{label}: the motion did not finish. Is the simulation paused?")
        result = done.result().result
        if result.error_code != 0:
            raise TaskError(f"{label}: controller error {result.error_code} {result.error_string}")

    def follow(self, path, label="move", speed=1.0):
        t, pos, vel = cl.timed(path, speed)
        self.send(self.arm, ARM, t[1:], pos[1:], vel[1:], label)

    def fingers(self, opening):
        seconds = max(0.6, abs(self.q[FINGERS[0]] - opening) / 0.04)
        self.settle()
        self.send(self.grip, FINGERS, [seconds], [[opening] * 2], [[0.0] * 2], "gripper")
        self.settle()

    def line(self, x, y, z, phi, speed=1.0, near=None):
        """Straight tool motion; the wrist turns to phi on the way."""
        q = self.joints()
        (px, py, pz), _ = cl.fk(q)
        start_phi = q[0] + math.pi / 2 - q[4]
        phi += math.pi * round((start_phi - phi) / math.pi)
        self.follow(cl.straight((px, py, pz, start_phi), (x, y, z, phi), q[4]), "straight move", speed)

    def swing_to(self, x, y, phi, z=CARRY):
        """Lift to height z, swing round the waist and stop above (x, y)."""
        self.make_vertical()
        q = self.joints()
        (px, py, pz), _ = cl.fk(q)
        if abs(pz - z) > 0.002:
            self.line(px, py, z, q[0] + math.pi / 2 - q[4])
            q = self.joints()
        self.follow(cl.swing(q, cl.ik(x, y, z, phi, 0.0), z), "swing")

    def make_vertical(self):
        """From the upright rest pose (or any other pose) to the working pose with the tool pointing down."""
        q = self.joints()
        (x, y, z), tilt = cl.fk(q)
        if tilt < 0.03:
            return
        if z < 0.25:                                       # low and tilted: rise straight up first
            up = np.array([q[0], 0.0, 0.0, 0.0, q[4]])
            self.follow(np.linspace(q, up, 40), "rise")
            q = self.joints()
        target = cl.ik(*READY, 0.0, 0.0)
        target[0] = q[0]
        target[4] = 0.0
        self.follow(np.linspace(q, target, 60), "ready")

    def rest(self):
        q = self.joints()
        (x, y, z), tilt = cl.fk(q)
        if tilt < 0.03 and z < CARRY - 0.01:
            self.line(x, y, CARRY, q[0] + math.pi / 2 - q[4])
            q = self.joints()
        self.follow(np.linspace(q, np.zeros(5), 60), "rest")
        self.fingers(0.0)

    # ------------------------------------------------------------ scene changes in Gazebo
    def gz_place(self, moves):
        """moves: {model: (x, y, z, yaw)} on the table, applied at once."""
        body = ", ".join(
            f'{{name: "{n}", position: {{x: {x:.5f}, y: {y:.5f}, z: {z + TABLE_H:.5f}}}, '
            f"orientation: {{z: {math.sin(a / 2):.6f}, w: {math.cos(a / 2):.6f}}}}}" for n, (x, y, z, a) in moves.items())
        cmd = ["gz", "service", "-s", f"{WORLD}/set_pose_vector", "--reqtype", "gz.msgs.Pose_V",
               "--reptype", "gz.msgs.Boolean", "--timeout", "8000", "--req", f"pose: [{body}]"]
        for _ in range(3):
            subprocess.run(cmd, capture_output=True, text=True, timeout=20)
            time.sleep(0.3)
            self.look()
            if all(n not in OBJECTS or math.dist(self.poses[n][:2], v[:2]) < 0.004 for n, v in moves.items()):
                return
        raise TaskError("Gazebo did not move the objects. Is the simulation running?")

    def home_pose(self, name):
        return (*cl.home_xy(name), OBJECTS[name]["size"][2] / 2 + 0.0005, 0.0)

    def set_barrier(self, key):
        x, y, deg = CFG["barrier"][key]
        self.gz_place({"barrier": (x, y, CFG["barrier"]["size"][2] / 2, math.radians(deg))})
        self.barrier_pub.publish(Float64MultiArray(data=[float(x), float(y), float(deg)]))

    def reset(self, names=None):
        if names is None:
            self.set_barrier("parked")
        self.gz_place({n: self.home_pose(n) for n in (names or OBJECTS)})

    def graspable(self, name):
        """None when the arm can pick the object where it is, else the reason."""
        x, y, z, _, up = self.poses[name]
        r = math.hypot(x, y)
        o = OBJECTS[name]
        if cl.in_bin(x, y):
            return "it is already in the bin"
        if z < -0.05:
            return "it fell off the table"
        if o["shape"] != "sphere" and up < 0.99:
            return "it is not standing upright"
        if abs(z - o["size"][2] / 2) > 0.006:
            return "it is not standing on the table"
        if not R_MIN - 0.005 <= r <= R_MAX + 0.005:
            return f"it is {100 * r:.0f} cm from the arm, outside {100 * R_MIN:.0f} to {100 * R_MAX:.0f} cm"
        return None

    def bring_back(self, names):
        """Named objects the arm cannot pick, and anything stacked, tipped or fallen, go back to their start positions."""
        self.look()
        away = [n for n in OBJECTS if self.graspable(n) and (n in names or not cl.in_bin(*self.poses[n][:2]))]
        if not away:
            return
        taken = [n for n in OBJECTS if n not in away and any(
            math.dist(self.poses[n][:2], cl.home_xy(a)) < 0.055 for a in away)]
        say(f"  back to their start positions: {', '.join(away + taken)}")
        self.reset(away + taken)

    # ------------------------------------------------------------ pick and place
    def others(self, *skip):
        return [(*self.poses[n][:2], cl.footprint(n)) for n in OBJECTS if n not in skip and self.poses[n][2] < 0.1]

    def pick(self, name, lift=CARRY):
        self.look()
        reason = self.graspable(name)
        if reason:
            raise TaskError(f"{name}: {reason}")
        x, y, z, yaw, _ = self.poses[name]
        waist, best = math.atan2(y, x), None
        for phi in cl.finger_directions(name, yaw):
            room = cl.finger_gap(x, y, phi, self.others(name))
            turn = abs(cl.ik(x, y, CARRY, phi, 0.0)[4])
            score = min(room, 0.015) - 0.001 * turn         # room for the fingers first, then the shorter wrist turn
            if best is None or score > best[0]:
                best = (score, room, phi)
        _, room, phi = best
        if room < 0.001:
            raise TaskError(f"{name}: another object stands too close, there is no room for the fingers")
        size = OBJECTS[name]["size"]
        base = z - size[2] / 2
        self.swing_to(x, y, phi)
        self.fingers(OPEN)
        self.line(x, y, base + cl.grasp_height(size), phi, SLOW)
        self.fingers(size[0] / 2 - SQUEEZE)
        gap = self.q[FINGERS[0]] + self.q[FINGERS[1]]
        if abs(gap - size[0]) > 0.004:
            raise TaskError(f"{name}: nothing between the fingers (gap {1000 * gap:.1f} mm, object {1000 * size[0]:.0f} mm)")
        self.line(x, y, lift, phi, 0.8)
        self.look()
        if self.poses[name][2] < z + 0.5 * (lift - base - cl.grasp_height(size)):
            raise TaskError(f"{name}: it slipped out of the fingers")
        say(f"  picked {name} at x={x:+.3f} y={y:+.3f}, gripper gap {1000 * gap:.1f} mm")
        return waist

    def put(self, name, x, y, base, phi):
        """Set the held object down at (x, y) with its underside at height base."""
        size = OBJECTS[name]["size"]
        z = base + 0.0015 + cl.grasp_height(size)
        self.swing_to(x, y, phi)
        self.line(x, y, z, phi, SLOW)
        self.fingers(min(OPEN, size[0] / 2 + 0.008))
        self.line(x, y, max(CARRY, z + 0.03), phi, 0.8)

    def put_in_bin(self, name, slot):
        self.put(name, *slot, CFG["bin"]["floor"], BIN_PHI)
        self.look()
        x, y, z = self.poses[name][:3]
        if not cl.in_bin(x, y) or z > CFG["bin"]["height"]:
            raise TaskError(f"{name}: it did not land in the bin (x={x:.3f} y={y:.3f} z={z:.3f})")
        say(f"  {name} is in the bin, {1000 * math.dist((x, y), slot):.0f} mm from its slot")

    def free_slots(self):
        self.look()
        return [s for s in reversed(cl.slots("right")) if self.slot_free(s)] + [
            s for s in cl.slots("left") if self.slot_free(s)]

    def slot_free(self, slot):
        return all(math.dist(slot, self.poses[n][:2]) > 0.042 for n in OBJECTS)

    def to_bin(self, name):
        slots = self.free_slots()
        if not slots:
            raise TaskError("The bin is full. Empty it with: cell reset")
        self.pick(name)
        self.put_in_bin(name, slots[0])


def object_name(args, default="cube_red"):
    if not args:
        return default
    hits = [n for n in OBJECTS if n == args[0]] or [n for n in OBJECTS if args[0] in n]
    if len(hits) != 1:
        raise TaskError(f"Object '{args[0]}'? Choose one of: {', '.join(OBJECTS)}")
    return hits[0]


# -------------------------------------------------------------------- the ten tasks
def task_home(c, args):
    """Every joint moves, and the reached angle is compared with the asked one."""
    c.rest()
    worst = 0.0
    for i, sweep in enumerate((60, 25, 40, 50, 90)):
        errors = []
        for deg in (sweep, 0):
            target = np.zeros(5)
            target[i] = math.radians(deg)
            c.follow(np.linspace(c.joints(), target, 20), ARM[i])
            c.settle()
            errors.append(abs(math.degrees(c.joints()[i]) - deg))
        worst = max(worst, *errors)
        say(f"  {ARM[i]:<18} 0 -> {sweep} -> 0 deg   largest error {max(errors):.2f} deg")
    for opening in (OPEN, 0.0):
        c.fingers(opening)
        say(f"  gripper            asked {2000 * opening:.0f} mm, measured "
            f"{1000 * (c.q[FINGERS[0]] + c.q[FINGERS[1]]):.1f} mm")
    if worst > 1.2:
        raise TaskError(f"joint error {worst:.2f} deg is above 1.2 deg")
    return f"5 joints and the gripper answer, largest error {worst:.2f} deg"


def task_pick(c, args):
    """One object into the bin."""
    name = object_name(args)
    c.bring_back([name])
    c.to_bin(name)
    c.rest()
    return f"{name} is in the bin"


def task_clear(c, args):
    """All six objects into the bin, nearest first."""
    c.reset()
    left = list(OBJECTS)
    while left:
        waist = c.joints()[0]
        name = min(left, key=lambda n: abs(math.atan2(c.poses[n][1], c.poses[n][0]) - waist))
        c.to_bin(name)
        left.remove(name)
    c.rest()
    c.look()
    inside = sum(cl.in_bin(*c.poses[n][:2]) for n in OBJECTS)
    if inside != len(OBJECTS):
        raise TaskError(f"only {inside} of {len(OBJECTS)} objects are in the bin")
    return f"{inside} of {len(OBJECTS)} objects are in the bin"


def task_sort(c, args):
    """Boxes to one side of the bin's divider, round parts to the other, largest first."""
    c.reset()
    for names, side in ((BOXES, "right"), (ROUND, "left")):
        by_size = sorted(names, key=lambda n: -np.prod(OBJECTS[n]["size"]))
        for name, slot in zip(by_size, reversed(cl.slots(side))):
            c.pick(name)
            c.put_in_bin(name, slot)
    c.rest()
    c.look()
    middle = CFG["bin"]["centre"][0]
    wrong = [n for n in OBJECTS if not cl.in_bin(*c.poses[n][:2]) or (c.poses[n][0] > middle) != (n in BOXES)]
    if wrong:
        raise TaskError(f"on the wrong side: {', '.join(wrong)}")
    return f"{len(BOXES)} boxes and {len(ROUND)} round parts are on their own sides of the bin"


def task_stack(c, args):
    """A tower of the three cubes, largest at the bottom."""
    c.reset()
    x, y = CFG["stack_pad"]["centre"]
    base = 0.0
    for name in STACK:
        c.pick(name)
        c.put(name, x, y, base, BIN_PHI)
        base += OBJECTS[name]["size"][2]
        c.look()
        say(f"  {name} placed, tower is {100 * base:.1f} cm high")
    c.rest()
    c.look()
    height, worst = 0.0, 0.0
    for name in STACK:
        px, py, pz, _, up = c.poses[name]
        h = OBJECTS[name]["size"][2]
        off = math.dist((px, py), (x, y))
        worst = max(worst, off)
        if abs(pz - height - h / 2) > 0.004 or up < 0.99 or off > 0.012:
            raise TaskError(f"the tower is not standing ({name} at x={px:.3f} y={py:.3f} z={pz:.3f})")
        height += h
    return f"tower of 3 cubes stands {100 * height:.1f} cm high, at most {1000 * worst:.1f} mm off centre"


def task_point(c, args):
    """Pick an object from a point you type: cell point X Y [OBJECT]."""
    values = args[:2] or ["0.20", "-0.18"]
    try:
        x, y = (float(v) for v in values)
    except ValueError:
        raise TaskError("Use: cell point X Y [OBJECT]   (metres, for example: cell point 0.20 -0.18)") from None
    name = object_name(args[2:])
    r = math.hypot(x, y)
    if not (math.isfinite(r) and R_MIN <= r <= R_MAX):
        raise TaskError(f"({x:g}, {y:g}) is {100 * r:.1f} cm from the arm. Choose a point "
                        f"{100 * R_MIN:.0f} to {100 * R_MAX:.0f} cm away.")
    b = CFG["bin"]
    if abs(x - b["centre"][0]) < b["inner"][0] / 2 + 0.05 and abs(y - b["centre"][1]) < b["inner"][1] / 2 + 0.05:
        raise TaskError("That point is in or right beside the bin. Choose another one.")
    c.bring_back([])
    blockers = [n for n in OBJECTS if n != name and math.dist(c.poses[n][:2], (x, y)) < 0.075]
    if blockers:                                           # other objects make room: into free places, not into the bin
        spots = [(R_MIN + 0.05, a) for a in (-95, -115, -135, -155)]
        moves = {}
        for n in blockers:
            for sr, a in spots:
                p = (sr * math.cos(math.radians(a)), sr * math.sin(math.radians(a)))
                busy = [c.poses[k][:2] for k in OBJECTS if k != n] + [m[:2] for m in moves.values()] + [(x, y)]
                if all(math.dist(p, q) > 0.08 for q in busy):
                    moves[n] = (*p, OBJECTS[n]["size"][2] / 2 + 0.0005, 0.0)
                    break
        if len(moves) < len(blockers):
            raise TaskError(f"{', '.join(blockers)} stand at that point. Run cell reset or choose another point.")
        say(f"  moved aside: {', '.join(blockers)}")
        c.gz_place(moves)
    c.gz_place({name: (x, y, OBJECTS[name]["size"][2] / 2 + 0.0005, 0.0)})
    say(f"  {name} stands at your point x={x:+.3f} y={y:+.3f}")
    c.to_bin(name)
    c.rest()
    return f"{name} went from ({x:g}, {y:g}) into the bin"


def task_find(c, args):
    """Find an object where it is now and pick it. If nobody moved it, it is first put somewhere random."""
    name = object_name(args)
    c.bring_back([name])
    x, y, _, yaw, _ = c.poses[name]
    if math.dist((x, y), cl.home_xy(name)) < 0.004:
        for _ in range(500):
            r, a, turn = random.uniform(R_MIN + 0.01, R_MAX - 0.01), random.uniform(-2.0, 0.55), random.uniform(-0.7, 0.7)
            p = (r * math.cos(a), r * math.sin(a))
            if all(math.dist(p, c.poses[n][:2]) > 0.08 for n in OBJECTS if n != name):
                c.gz_place({name: (*p, OBJECTS[name]["size"][2] / 2 + 0.0005, turn)})
                say(f"  {name} was moved to a random place")
                break
        else:
            raise TaskError("no free place on the table; run cell reset")
    x, y, _, yaw, _ = c.poses[name]
    say(f"  seen at x={x:+.3f} y={y:+.3f}, turned {math.degrees(yaw):.0f} deg")
    c.to_bin(name)
    c.rest()
    return f"{name} was found at ({x:.3f}, {y:.3f}), turned {math.degrees(yaw):.0f} deg, and is in the bin"


def task_line(c, args):
    """The tool draws a straight line, and the measured path is compared with a ruler line."""
    a, b, z = np.array([0.245, -0.15]), np.array([0.245, 0.15]), 0.12
    c.swing_to(*a, math.pi / 2, z)
    c.fingers(0.0)
    worst = 0.0
    for start, end in ((a, b), (b, a)):
        c.recorder = []
        c.line(*end, z, math.pi / 2, SLOW)
        rec, c.recorder = c.recorder, None
        d = (end - start) / np.linalg.norm(end - start)
        tool = np.array([cl.fk(q)[0] for _, q in rec])
        rel = tool[:, :2] - start
        side = rel[:, 0] * d[1] - rel[:, 1] * d[0]
        dev = np.hypot(side, tool[:, 2] - z).max()
        worst = max(worst, dev)
        say(f"  {100 * np.linalg.norm(end - start):.0f} cm line, {len(rec)} samples, "
            f"largest distance from the line {1000 * dev:.2f} mm")
    bow = math.hypot(*a) - a[0]
    say(f"  (turning only the waist between the same points would bow out by {1000 * bow:.0f} mm)")
    c.rest()
    if worst > 0.004:
        raise TaskError(f"the tool left the line by {1000 * worst:.1f} mm (limit 4 mm)")
    return f"30 cm straight line, never more than {1000 * worst:.1f} mm off"


def task_avoid(c, args):
    """Carry an object to the bin past a barrier that blocks the direct way."""
    name = object_name(args)
    c.reset()
    c.set_barrier("task")
    try:
        bx, by, deg = CFG["barrier"]["task"]
        size = CFG["barrier"]["size"]
        box = (np.array([bx, by, size[2] / 2]), size, math.radians(deg))
        slot = c.free_slots()[0]
        c.pick(name)
        q = c.joints()
        (x, y, _), _ = cl.fk(q)
        phi, radius = q[0] + math.pi / 2 - q[4], cl.footprint(name)

        def way(z):
            up = cl.ik(x, y, z, phi, q[4])
            return cl.swing(up, cl.ik(*slot, z, BIN_PHI, 0.0), z)
        direct = cl.clearance(way(CARRY), box, radius)
        say(f"  direct way: {'blocked, it would go %.0f mm into the barrier' % (-1000 * direct) if direct < 0 else 'free'}")
        for z in np.arange(CARRY, 0.27, 0.01):
            try:
                gap = cl.clearance(way(z), box, radius)
            except Unreachable:
                continue
            if gap >= 0.015:
                break
        else:
            raise TaskError("no safe way past the barrier")
        say(f"  new way: over the barrier at {100 * z:.0f} cm, smallest gap {1000 * gap:.0f} mm")
        c.barrier_hits = 0
        c.swing_to(*slot, BIN_PHI, float(z))
        hits = c.barrier_hits
        c.put_in_bin(name, slot)
        c.rest()
        if hits or c.barrier_hits:
            raise TaskError("the barrier was touched")
    finally:
        c.set_barrier("parked")
    return f"{name} went over the barrier with {1000 * gap:.0f} mm to spare and no contact"


def task_report(c, args):
    """Pick an object while recording torque, grip force and friction; writes a table, a CSV file and a plot."""
    name = object_name(args)
    c.bring_back([name])
    rows, latest = [], {}
    limits = [1.68, 6.0, 3.0, 1.079, 0.16]
    subs = [c.create_subscription(Float64MultiArray, f"/dynamics/{k}",
                                  lambda m, k=k: latest.__setitem__(k, (time.monotonic(), list(m.data))), 10)
            for k in ("model_torque", "grip")]
    t0 = c.stamp

    def sample():
        if "model_torque" in latest:
            when, grip = latest.get("grip", (0, None))
            rows.append([c.stamp - t0] + [c.effort.get(j, 0.0) for j in ARM] + latest["model_torque"][1]
                        + (grip if grip and time.monotonic() - when < 1.0 else [0.0, 0.0, 0.0]))
    timer = c.create_timer(0.05, sample)
    try:
        c.to_bin(name)
        c.rest()
    finally:
        c.destroy_timer(timer)
        for s in subs:
            c.destroy_subscription(s)
    if not rows:
        raise TaskError("no torque data from the dynamics node")
    data = np.array(rows)
    # Gazebo gives one-sample spikes when the fingers touch the object, so peaks are taken from a 0.25 s median
    windows = np.lib.stride_tricks.sliding_window_view(data[:, 1:11], 5, axis=0) if len(data) >= 5 else data[:, 1:11, None]
    peaks = np.abs(np.median(windows, axis=-1)).max(axis=0)
    say(f"\n  {'joint':<18}{'calculated':>12}{'in Gazebo':>12}{'motor limit':>13}{'used':>8}")
    used = []
    for i, joint in enumerate(ARM):
        used.append(100 * max(peaks[i], peaks[5 + i]) / limits[i])
        say(f"  {joint:<18}{peaks[5 + i]:>8.2f} N m{peaks[i]:>8.2f} N m{limits[i]:>9.2f} N m{used[-1]:>6.0f} %")
    held = data[data[:, 11] > 0.5]
    if not len(held):
        raise TaskError("no grip force was measured")
    squeeze, weight, friction = np.median(held[:, 11]), held[0, 12], np.median(held[:, 13])
    say(f"  grip: {squeeze:.1f} N per finger. Friction can carry {friction:.1f} N, "
        f"{name} weighs {weight:.2f} N (safety x{friction / weight:.0f})")
    say("  (calculated = masses and motion; Gazebo's own value leaves out most of the acceleration part)\n")
    OUT.mkdir(exist_ok=True)
    head = (["time_s"] + [f"{j}_measured_Nm" for j in ARM] + [f"{j}_model_Nm" for j in ARM]
            + ["squeeze_N", "weight_N", "friction_available_N"])
    with open(OUT / "task10_dynamics.csv", "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([head] + [[f"{v:.4f}" for v in r] for r in rows])
    say(f"  data: {OUT / 'task10_dynamics.csv'}")
    plot(data, name, limits)
    return f"highest motor load {max(used):.0f} % ({ARM[int(np.argmax(used))]}), grip safety x{friction / weight:.0f}"


def plot(data, name, limits):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        say("  no plot: install it with  sudo apt install python3-matplotlib")
        return
    fig, axes = plt.subplots(3, 2, figsize=(11, 8), sharex=True)
    for i, ax in enumerate(axes.flat):
        if i < 5:
            ax.plot(data[:, 0], data[:, 1 + i], color="#1f5fa8", label="measured in Gazebo")
            ax.plot(data[:, 0], data[:, 6 + i], color="#e07b1a", lw=1, ls="--", label="calculated from the masses")
            ax.set_title(f"{ARM[i].replace('_', ' ')} (motor limit {limits[i]:g} N m)", fontsize=10)
            ax.set_ylabel("torque, N m")
        else:
            ax.plot(data[:, 0], data[:, 13], color="#2f8f4e", label="friction available")
            ax.plot(data[:, 0], data[:, 12], color="#b3312c", label="weight of the object")
            ax.set_title("grip on the object", fontsize=10)
            ax.set_ylabel("force, N")
            ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
    axes[0, 0].legend(fontsize=8)
    for ax in axes[-1]:
        ax.set_xlabel("time, s")
    fig.suptitle(f"CS-113 arm: {name} from the table into the bin")
    fig.tight_layout()
    fig.savefig(OUT / "task10_dynamics.png", dpi=130)
    say(f"  plot: {OUT / 'task10_dynamics.png'}")


TASKS = [("home", task_home), ("pick", task_pick), ("clear", task_clear), ("sort", task_sort), ("stack", task_stack),
         ("point", task_point), ("find", task_find), ("line", task_line), ("avoid", task_avoid), ("report", task_report)]


def run_task(c, number, args):
    name, function = TASKS[number - 1]
    say(f"\n[{number}/10] {name}: {function.__doc__.splitlines()[0]}")
    start = time.monotonic()
    try:
        result, ok = function(c, args), True
    except (TaskError, Unreachable) as error:
        result, ok = str(error), False
    say(f"  {'DONE' if ok else 'FAILED'}: {result}  ({time.monotonic() - start:.0f} s)")
    return ok, result


def main():
    args = sys.argv[1:]
    names = [n for n, _ in TASKS]
    command = args.pop(0) if args else "all"
    if command.isdigit() and 1 <= int(command) <= len(TASKS):
        command = names[int(command) - 1]
    if command not in names + ["all", "reset", "rest", "where"]:
        say("Run 'cell help' for the list of commands.")
        return 2
    rclpy.init()
    c = Cell()
    try:
        c.connect()
        if command == "reset":
            c.reset()
            say("Objects are back at their start positions.")
        elif command == "rest":
            c.rest()
        elif command == "where":
            for n in OBJECTS:
                x, y, z, yaw, _ = c.poses[n]
                say(f"{n:<16} x={x:+.3f} y={y:+.3f} z={z:.3f}  turned {math.degrees(yaw):4.0f} deg  "
                    f"{c.graspable(n) or 'can be picked'}")
        elif command == "all":
            c.reset()
            results = []
            for i in range(1, len(TASKS) + 1):
                ok, text = run_task(c, i, [])
                results.append({"task": i, "name": names[i - 1], "ok": ok, "result": text})
                if not ok:                                   # leave a clean start for the next task
                    c.fingers(OPEN)
                    c.rest()
                    c.reset()
            say("\nSummary")
            for r in results:
                say(f"  {r['task']:>2}  {r['name']:<7} {'DONE  ' if r['ok'] else 'FAILED'}  {r['result']}")
            OUT.mkdir(exist_ok=True)
            (OUT / "summary.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
            return 0 if all(r["ok"] for r in results) else 1
        else:
            return 0 if run_task(c, names.index(command) + 1, args)[0] else 1
        return 0
    except (TaskError, Unreachable, OSError, subprocess.TimeoutExpired) as error:
        say(f"CS-113 workcell: {error}")
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        c.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
