#!/usr/bin/env python3
"""Live dynamics of the arm: joint torque, velocity, acceleration, link masses, gripper contacts and friction.

Inputs
  /robot_description          (URDF: masses, inertias, joint frames)
  /joint_states               (q, q', and the simulator's measured joint effort when hardware has it)
  /model/<obj>/odometry       (Gazebo: where each object is)
  /contacts/<obj>             (Gazebo contact sensor on each object: what touches it, where, how hard)

Computed
  q''           joint acceleration, differentiated from q' and low-pass filtered
  tau_model     inverse dynamics (recursive Newton-Euler) for q, q', q'' with the URDF masses,
                plus the held object as a point mass
  tau_gravity   the part of tau_model needed just to hold the arm against gravity
  grip / friction  finger squeeze force N, friction available 2*mu*N, friction needed m*|g + a|

Outputs
  /dynamics/markers           visualization_msgs/MarkerArray for RViz (labels, contacts, force arrows)
  /dynamics/table             std_msgs/String, the text table that `cell dynamics` prints
  /dynamics/acceleration      std_msgs/Float64MultiArray, waist .. wrist roll (rad/s^2)
  /dynamics/model_torque      std_msgs/Float64MultiArray, waist .. wrist roll (N m)
  /dynamics/gravity_torque    std_msgs/Float64MultiArray, waist .. wrist roll (N m)
  /dynamics/measured_torque   std_msgs/Float64MultiArray, waist .. wrist roll (N m, from the simulator)
  /dynamics/grip              std_msgs/Float64MultiArray, while holding: squeeze, weight, friction available (N)
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, Float64MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

from cell_lib import ARM, CFG, FINGERS, OBJECTS, OPEN, TABLE_H

try:
    from ros_gz_interfaces.msg import Contacts
except ImportError:          # mock-only installs without ros_gz
    Contacts = None

G = np.array([0.0, 0.0, -9.81])


# ----------------------------------------------------------------------------- small maths
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(a, t):
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


def T(R, p):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = R, p
    return m


def parse_origin(el):
    o = el.find("origin") if el is not None else None
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return T(rpy_matrix(*rpy), np.array(xyz))


class Body:
    """Mass, COM and inertia (about the COM) in its link frame."""

    def __init__(self, m=0.0, c=None, I=None):
        self.m, self.c = m, np.zeros(3) if c is None else c
        self.I = np.zeros((3, 3)) if I is None else I

    def add(self, other, Tf):
        """Add `other` (expressed in a frame at transform Tf from this link) - composite rigid body."""
        if other.m <= 0:
            return
        R, p = Tf[:3, :3], Tf[:3, 3]
        oc = R @ other.c + p
        m = self.m + other.m
        c = (self.m * self.c + other.m * oc) / m

        def shift(I, mass, d):
            return I + mass * (d @ d * np.eye(3) - np.outer(d, d))
        self.I = shift(self.I, self.m, self.c - c) + shift(R @ other.I @ R.T, other.m, oc - c)
        self.m, self.c = m, c


class Robot:
    def __init__(self, urdf):
        root = ET.fromstring(urdf)
        self.links = {}
        for l in root.findall("link"):
            inr = l.find("inertial")
            if inr is None or inr.find("mass") is None:
                self.links[l.get("name")] = Body()
                continue
            To = parse_origin(inr)
            i = inr.find("inertia")
            I = np.array([[float(i.get("ixx", 0)), float(i.get("ixy", 0)), float(i.get("ixz", 0))],
                          [float(i.get("ixy", 0)), float(i.get("iyy", 0)), float(i.get("iyz", 0))],
                          [float(i.get("ixz", 0)), float(i.get("iyz", 0)), float(i.get("izz", 0))]])
            R = To[:3, :3]
            self.links[l.get("name")] = Body(float(inr.find("mass").get("value")), To[:3, 3], R @ I @ R.T)
        self.joints = {}
        self.child_joint = {}
        for j in root.findall("joint"):
            ax = j.find("axis")
            a = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()])
            lim = j.find("limit")
            info = dict(name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
                        child=j.find("child").get("link"), origin=parse_origin(j), axis=a,
                        effort=float(lim.get("effort", 0)) if lim is not None else 0.0)
            self.joints[info["name"]] = info
            self.child_joint[info["child"]] = info
        # chain world .. gripper, joints in order (fixed ones included)
        self.chain = []
        link = self.joints[ARM[-1]]["child"]
        while link in self.child_joint:
            j = self.child_joint[link]
            self.chain.insert(0, j)
            link = j["parent"]
        self.root = link
        self.tip = self.joints[ARM[-1]]["child"]
        self.chain_links = {j["child"] for j in self.chain}

    def joint_transform(self, j, q):
        Tf = j["origin"].copy()
        if j["type"] in ("revolute", "continuous"):
            Tf = Tf @ T(axis_angle(j["axis"], q), np.zeros(3))
        elif j["type"] == "prismatic":
            Tf = Tf @ T(np.eye(3), j["axis"] / np.linalg.norm(j["axis"]) * q)
        return Tf

    def subtree(self, link, pos, Tf=np.eye(4)):
        """Bodies below `link` that are not on the arm chain, as (body, transform from `link`)."""
        out = []
        for j in self.joints.values():
            if j["parent"] == link and j["child"] not in self.chain_links:
                Tc = Tf @ self.joint_transform(j, pos.get(j["name"], 0.0))
                out.append((self.links[j["child"]], Tc, j["child"]))
                out += self.subtree(j["child"], pos, Tc)
        return out

    def fk(self, pos):
        """World transform of every chain link and of tool0 (if present)."""
        Tw = {self.root: np.eye(4)}
        Tcur = np.eye(4)
        for j in self.chain:
            Tcur = Tcur @ self.joint_transform(j, pos.get(j["name"], 0.0))
            Tw[j["child"]] = Tcur
        for _, Tc, name in self.subtree(self.tip, pos):
            Tw[name] = Tw[self.tip] @ Tc
        return Tw

    def rnea(self, pos, vel, acc, payload=None, gravity=True):
        """Joint torques for the arm joints. payload = (mass, point in tip frame)."""
        # Bodies per chain link; the gripper (fixed links + fingers) and the payload are lumped into the gripper link.
        bodies = []
        for j in self.chain:
            b = Body(self.links[j["child"]].m, self.links[j["child"]].c.copy(), self.links[j["child"]].I.copy())
            if j["child"] == self.tip:
                for sb, Tc, _ in self.subtree(self.tip, pos):
                    b.add(sb, Tc)
                if payload is not None and payload[0] > 0:
                    b.add(Body(payload[0], np.zeros(3)), T(np.eye(3), payload[1]))
            bodies.append(b)
        n = len(self.chain)
        w = np.zeros(3)
        dw = np.zeros(3)
        a = -G.copy() if gravity else np.zeros(3)   # base accelerating upward = gravity on every link
        Rs, ps, axes, F, N = [], [], [], [], []
        for j, b in zip(self.chain, bodies):
            Tf = self.joint_transform(j, pos.get(j["name"], 0.0))
            R, p = Tf[:3, :3], j["origin"][:3, 3]
            rev = j["type"] in ("revolute", "continuous")
            z = j["axis"] / np.linalg.norm(j["axis"]) if rev else np.zeros(3)
            qd, qdd = (vel.get(j["name"], 0.0), acc.get(j["name"], 0.0)) if rev else (0.0, 0.0)
            a = R.T @ (a + np.cross(dw, p) + np.cross(w, np.cross(w, p)))
            w_new = R.T @ w + z * qd
            dw = R.T @ dw + z * qdd + np.cross(w_new, z * qd)
            w = w_new
            ac = a + np.cross(dw, b.c) + np.cross(w, np.cross(w, b.c))
            F.append(b.m * ac)
            N.append(b.I @ dw + np.cross(w, b.I @ w))
            Rs.append(R)
            ps.append(p)
            axes.append(z)
        f = np.zeros(3)
        nn = np.zeros(3)
        tau = {}
        for i in range(n - 1, -1, -1):
            if i + 1 < n:
                Rn, pn = Rs[i + 1], ps[i + 1]
                fc, nc = Rn @ f, Rn @ nn
            else:
                fc, nc, pn = np.zeros(3), np.zeros(3), np.zeros(3)
            nn = N[i] + nc + np.cross(bodies[i].c, F[i]) + np.cross(pn, fc)
            f = F[i] + fc
            tau[self.chain[i]["name"]] = float(nn @ axes[i])
        return tau


# ----------------------------------------------------------------------------- node
class DynamicsMonitor(Node):
    def __init__(self):
        super().__init__("dynamics_monitor")
        self.objects = self.declare_parameter("objects", list(OBJECTS)).value
        masses = self.declare_parameter("object_masses", [o["mass"] for o in OBJECTS.values()]).value
        self.mass = dict(zip(self.objects, masses))
        self.mu = self.declare_parameter("friction_mu", float(CFG["friction"])).value   # the lower of finger (1.5) and object
        self.rate = self.declare_parameter("rate", 5.0).value
        self.filter = self.declare_parameter("acc_filter", 0.2).value
        self.robot = None
        self.pos, self.vel, self.eff, self.acc = {}, {}, {}, {}
        self.last_t = None
        self.now = 0.0       # simulated time, from /joint_states: /clock comes 1000 times per second and costs too much here
        self.obj_pose = {}
        self.contacts = {}   # obj -> (time, list of (other, point, normal, force, depth))
        self.max_tau = {}
        self.pub_mk = self.create_publisher(MarkerArray, "/dynamics/markers", 10)
        self.pub_tab = self.create_publisher(String, "/dynamics/table", 10)
        self.pubs = {k: self.create_publisher(Float64MultiArray, f"/dynamics/{k}", 10)
                     for k in ("acceleration", "model_torque", "gravity_torque", "measured_torque", "grip")}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_urdf, latched)
        self.create_subscription(JointState, "/joint_states", self.on_js, 50)
        # Gazebo sends the contacts at every physics step, thousands of messages per second. This node is never spun, so
        # they are not turned into Python objects; tick() takes only the newest one of each object.
        self.contact_reader = rclpy.create_node("dynamics_contacts")
        self.contact_subs = {}
        for o in self.objects:
            self.create_subscription(Odometry, f"/model/{o}/odometry",
                                     lambda m, o=o: self.obj_pose.__setitem__(
                                         o, np.array([m.pose.pose.position.x, m.pose.pose.position.y,
                                                      m.pose.pose.position.z - TABLE_H])), 10)
            if Contacts is not None:
                self.contact_subs[o] = self.contact_reader.create_subscription(Contacts, f"/contacts/{o}", lambda m: None, 1)
        self.create_timer(1.0 / self.rate, self.tick)

    def on_urdf(self, msg):
        self.robot = Robot(msg.data)
        self.get_logger().info(f"dynamics: {len(self.robot.chain)} chain joints, "
                               f"arm mass {sum(self.robot.links[j['child']].m for j in self.robot.chain):.1f} kg")

    def on_js(self, msg):
        t = self.now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for i, n in enumerate(msg.name):
            v_old = self.vel.get(n)
            self.pos[n] = msg.position[i] if i < len(msg.position) else 0.0
            v = msg.velocity[i] if i < len(msg.velocity) else 0.0
            if len(msg.effort) > i and math.isfinite(msg.effort[i]):
                self.eff[n] = msg.effort[i]
            if v_old is not None and self.last_t is not None and t > self.last_t:
                raw = (v - v_old) / (t - self.last_t)
                self.acc[n] = (1 - self.filter) * self.acc.get(n, 0.0) + self.filter * raw
            self.vel[n] = v
        self.last_t = t

    def read_contacts(self):
        for o, sub in self.contact_subs.items():
            with sub.handle:
                newest = sub.handle.take_message(sub.msg_type, sub.raw)
            if newest is not None:
                self.on_contacts(o, newest[0])

    def on_contacts(self, obj, msg):
        now = self.now
        lst = []
        for c in msg.contacts:
            n1, n2 = c.collision1.name, c.collision2.name
            other = n2 if n1.split("::")[0] == obj else n1
            parts = other.split("::")
            other = "/".join(parts[:2]) if len(parts) >= 2 else other   # e.g. table/link, cs113_arm/left_finger_link
            for k, p in enumerate(c.positions):
                nrm = c.normals[k] if k < len(c.normals) else None
                force = 0.0
                if k < len(c.wrenches):
                    fw = c.wrenches[k].body_1_wrench.force
                    force = math.sqrt(fw.x ** 2 + fw.y ** 2 + fw.z ** 2)
                lst.append((other, np.array([p.x, p.y, p.z - TABLE_H]),
                            None if nrm is None else np.array([nrm.x, nrm.y, nrm.z]), force,
                            c.depths[k] if k < len(c.depths) else 0.0))
        self.contacts[obj] = (now, lst)

    # -- what is held: an object near the TCP and touched by both fingers, or lifted with the TCP
    def held_object(self, Tw):
        if "tool0" not in Tw:
            return None
        tcp = Tw["tool0"][:3, 3]
        now = self.now
        for o in self.objects:
            p = self.obj_pose.get(o)
            if p is None or np.linalg.norm(p - tcp) > 0.045:
                continue
            t, lst = self.contacts.get(o, (0, []))
            fingers = {"left" for c in lst if "left_finger" in c[0]} | {"right" for c in lst if "right_finger" in c[0]}
            on_support = any(c[0].startswith(("table", "bin")) for c in lst) and now - t < 0.5
            open_gap = 2 * min(self.pos.get(f, OPEN) for f in FINGERS)
            squeezing = all(abs(self.eff.get(f, 0.0)) > 0.5 for f in FINGERS)
            if open_gap > 2 * OPEN - 0.001 and not squeezing:
                continue                                  # fingers fully open: not holding
            if len(fingers) == 2 or squeezing or not on_support:
                return o
        return None

    def tick(self):
        if self.robot is None or not all(j in self.pos for j in ARM):
            return
        self.read_contacts()
        Tw = self.robot.fk(self.pos)
        held = self.held_object(Tw)
        payload = None
        if held is not None and held in self.obj_pose:
            Tt = Tw[self.robot.tip]
            local = Tt[:3, :3].T @ (self.obj_pose[held] - Tt[:3, 3])
            payload = (self.mass.get(held, 0.0), local)
        tau = self.robot.rnea(self.pos, self.vel, self.acc, payload)
        tau_g = self.robot.rnea(self.pos, {}, {}, payload)
        for j in ARM:
            self.max_tau[j] = max(self.max_tau.get(j, 0.0), abs(tau[j]))
        meas_ok = any(abs(self.eff.get(j, 0.0)) > 1e-6 for j in ARM)

        for key, vals in (("acceleration", [self.acc.get(j, 0.0) for j in ARM]),
                          ("model_torque", [tau[j] for j in ARM]),
                          ("gravity_torque", [tau_g[j] for j in ARM]),
                          ("measured_torque", [self.eff.get(j, 0.0) for j in ARM])):
            self.pubs[key].publish(Float64MultiArray(data=vals))

        # grip and friction
        grip = None
        if held is not None:
            nf = [abs(self.eff.get(f, 0.0)) for f in FINGERS]
            n_grip = min(nf) if all(v > 0 for v in nf) else 0.0
            m = self.mass.get(held, 0.0)
            need = m * 9.81                      # friction must carry the weight (vertical grip)
            avail = 2 * self.mu * n_grip
            grip = (held, m, n_grip, need, avail)
            self.pubs["grip"].publish(Float64MultiArray(data=[n_grip, need, avail]))

        self.publish_table(tau, tau_g, meas_ok, held, grip)
        self.publish_markers(Tw, tau, meas_ok, grip)

    def publish_table(self, tau, tau_g, meas_ok, held, grip):
        L = ["CS-113 WORKCELL - LIVE DYNAMICS  (torque N m, velocity rad/s, acceleration rad/s^2)", "",
             f"{'joint':<18}{'q deg':>8}{'vel':>8}{'acc':>8}{'tau model':>11}{'tau grav':>10}"
             f"{'tau meas':>10}{'peak':>8}{'limit':>7}"]
        limits = [self.robot.joints[j]["effort"] for j in ARM]
        for i, j in enumerate(ARM):
            meas = f"{self.eff.get(j, 0.0):10.2f}" if meas_ok else f"{'-':>10}"
            L.append(f"{j:<18}{math.degrees(self.pos[j]):8.1f}{self.vel.get(j, 0.0):8.3f}{self.acc.get(j, 0.0):8.3f}"
                     f"{tau[j]:11.2f}{tau_g[j]:10.2f}{meas}{self.max_tau[j]:8.2f}{limits[i]:7.2f}")
        L.append("")
        masses = [(j["child"], self.robot.links[j["child"]].m) for j in self.robot.chain
                  if self.robot.links[j["child"]].m > 0]
        L.append("link mass kg: " + "  ".join(f"{n.replace('_link', '')} {m:.2f}" for n, m in masses)
                 + f"   fingers {sum(b.m for b, _, _ in self.robot.subtree(self.robot.tip, self.pos)):.2f}")
        L.append("object mass kg: " + "  ".join(f"{o} {self.mass[o]:.3f}" for o in self.objects))
        L.append("")
        if grip is not None:
            o, m, n, need, avail = grip
            ok = "OK" if avail >= need else "SLIPPING"
            L.append(f"holding {o}: weight {need:.2f} N, finger squeeze {n:.1f} N per finger, mu {self.mu:.2f}")
            L.append(f"  friction available 2*mu*N = {avail:.1f} N  vs needed {need:.2f} N  -> {ok}"
                     + (f" (safety x{avail / need:.1f})" if need > 0 and avail > 0 else ""))
        else:
            L.append("holding: nothing")
        now = self.now
        L.append("contacts:")
        any_c = False
        for o in self.objects:
            t, lst = self.contacts.get(o, (0, []))
            if not lst or now - t > 0.5:
                continue
            any_c = True
            by = {}
            for other, _, _, f, d in lst:
                k = other
                s = by.setdefault(k, [0, 0.0, 0.0])
                s[0] += 1
                s[1] += f
                s[2] = max(s[2], d)
            L.append(f"  {o:<16}" + "; ".join(f"{k}: {v[0]} pts" + (f", {v[1]:.1f} N" if v[1] > 0 else "")
                                             + f", depth {v[2] * 1000:.1f} mm" for k, v in by.items()))
        if not any_c:
            L.append("  none")
        if not meas_ok:
            L.append("")
            L.append("tau meas: the hardware reports no effort (mock hardware); tau model is computed.")
        self.pub_tab.publish(String(data="\n".join(L)))

    def publish_markers(self, Tw, tau, meas_ok, grip):
        arr = MarkerArray()
        stamp = Time(seconds=self.now).to_msg()
        life = Duration(sec=0, nanosec=int(6e8))

        def mk(ns, i, typ):
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
            m.pose.orientation.w = 1.0
            m.lifetime = life
            return m

        for i, j in enumerate(ARM):
            jn = self.robot.joints[j]
            P = Tw[jn["parent"]] @ jn["origin"]
            m = mk("joint_dynamics", i, Marker.TEXT_VIEW_FACING)
            m.pose.position = Point(x=P[0, 3], y=P[1, 3] - 0.13, z=P[2, 3] + 0.04)
            m.scale.z = 0.014
            # no spaces in the labels: RViz2 draws a space much too wide in small text
            m.text = f"{j.replace('_joint', '')}:{tau[j]:.2f}Nm\n{self.vel.get(j, 0.0):.2f}rad/s"
            load = min(1.0, abs(tau[j]) / self.robot.joints[j]["effort"])
            m.color = ColorRGBA(r=1.0, g=1.0 - load, b=1.0 - load, a=1.0)
            arr.markers.append(m)
        for i, jn in enumerate(self.robot.chain):
            name = jn["child"]
            b = self.robot.links[name]
            if b.m <= 0:
                continue
            Tl = Tw[name]
            c = Tl[:3, :3] @ b.c + Tl[:3, 3]
            m = mk("link_mass", i, Marker.TEXT_VIEW_FACING)
            m.pose.position = Point(x=c[0], y=c[1] + 0.10, z=c[2])
            m.scale.z = 0.013
            m.text = f"{name.replace('_link', '')}:{b.m:.2f}kg"
            m.color = ColorRGBA(r=0.6, g=0.9, b=1.0, a=1.0)
            arr.markers.append(m)
            s = mk("link_com", i, Marker.SPHERE)
            s.pose.position = Point(x=c[0], y=c[1], z=c[2])
            s.scale.x = s.scale.y = s.scale.z = 0.012
            s.color = ColorRGBA(r=0.6, g=0.9, b=1.0, a=0.9)
            arr.markers.append(s)
        now = self.now
        k = 0
        for o in self.objects:
            t, lst = self.contacts.get(o, (0, []))
            if now - t > 0.5:
                continue
            for other, p, nrm, f, _ in lst[:40]:
                finger = "finger" in other or "gripper" in other
                col = ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0) if finger else ColorRGBA(r=1.0, g=0.3, b=0.3, a=1.0)
                s = mk("contacts", k, Marker.SPHERE)
                s.pose.position = Point(x=p[0], y=p[1], z=p[2])
                s.scale.x = s.scale.y = s.scale.z = 0.006
                s.color = col
                arr.markers.append(s)
                if nrm is not None:
                    a = mk("contact_force", k, Marker.ARROW)
                    length = 0.015 + min(0.05, 0.002 * f)
                    a.points = [Point(x=p[0], y=p[1], z=p[2]),
                                Point(x=p[0] + nrm[0] * length, y=p[1] + nrm[1] * length,
                                      z=p[2] + nrm[2] * length)]
                    a.scale.x, a.scale.y, a.scale.z = 0.002, 0.004, 0.005
                    a.color = col
                    arr.markers.append(a)
                k += 1
        if grip is not None and "tool0" in Tw:
            o, m_, n, need, avail = grip
            tcp = Tw["tool0"][:3, 3]
            g = mk("grip", 0, Marker.TEXT_VIEW_FACING)
            g.pose.position = Point(x=tcp[0], y=tcp[1], z=tcp[2] + 0.16)
            g.scale.z = 0.016
            state = "OK" if avail >= need else "SLIP"
            g.text = f"{o}:{need:.2f}N\nsqueeze:{n:.0f}N\nfriction:{avail:.0f}N({state})"
            g.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0) if state != "SLIP" else ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0)
            arr.markers.append(g)
        self.pub_mk.publish(arr)


def main():
    rclpy.init()
    node = DynamicsMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.contact_reader.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
