#!/usr/bin/env python3
"""Show the workcell in RViz2: table, bin, barrier, the live objects and the path of the tool."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray

from cell_lib import ARM, CFG, OBJECTS, TABLE_H, fk

KIND = {"box": Marker.CUBE, "cylinder": Marker.CYLINDER, "sphere": Marker.SPHERE}


class Scene(Node):
    def __init__(self):
        super().__init__("cell_scene")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "/workcell/scene", latched)
        self.trail_pub = self.create_publisher(Path, "/workcell/tool_path", 10)
        self.poses, self.trail = {}, Path()
        self.trail.header.frame_id = "world"
        self.barrier = CFG["barrier"]["parked"]
        for name in OBJECTS:
            self.create_subscription(Odometry, f"/model/{name}/odometry",
                                     lambda m, n=name: self.poses.__setitem__(n, m.pose.pose), 5)
        self.create_subscription(JointState, "/joint_states", lambda m: self.q.update(zip(m.name, m.position)), 1)
        self.create_subscription(Float64MultiArray, "/workcell/barrier",
                                 lambda m: setattr(self, "barrier", list(m.data)), latched)
        self.create_timer(0.2, self.tick)
        self.create_timer(0.04, self.add_to_trail)
        self.q = {}

    def add_to_trail(self):
        q = self.q
        if not all(j in q for j in ARM):
            return
        tool, _ = fk([q[j] for j in ARM])
        if self.trail.poses:
            p = self.trail.poses[-1].pose.position
            if math.dist((p.x, p.y, p.z), tool) < 0.005:
                return
        s = PoseStamped()
        s.header.frame_id = "world"
        s.pose.position.x, s.pose.position.y, s.pose.position.z = (float(v) for v in tool)
        s.pose.orientation.w = 1.0
        self.trail.poses = (self.trail.poses + [s])[-300:]

    def tick(self):
        if self.trail.poses:
            self.trail_pub.publish(self.trail)
        out = MarkerArray()

        def add(kind, xyz, size, rgb, q=None):
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type = "world", "workcell", len(out.markers), kind
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in xyz)
            m.pose.orientation = q or Quaternion(w=1.0)
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in size)
            m.color.r, m.color.g, m.color.b = (float(v) for v in rgb)
            m.color.a = 1.0
            out.markers.append(m)

        t, b, s, w = CFG["table"], CFG["bin"], CFG["stack_pad"], CFG["barrier"]
        (sx, sy), (cx, cy), top, leg = t["size"], t["centre"], t["top"], t["leg"]
        add(Marker.CUBE, (cx, cy, -top / 2 - 0.0005), (sx, sy, top), (0.72, 0.56, 0.40))
        for a, c in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            add(Marker.CUBE, (cx + a * (sx - leg) / 2, cy + c * (sy - leg) / 2, -(TABLE_H + top) / 2),
                (leg, leg, TABLE_H - top), (0.25, 0.26, 0.29))
        add(Marker.CUBE, (*s["centre"], 0.0003), (s["size"], s["size"], 0.0006), (0.93, 0.93, 0.90))
        (bx, by), (ix, iy), wall, f, h = b["centre"], b["inner"], b["wall"], b["floor"], b["height"]
        blue = (0.20, 0.34, 0.52)
        add(Marker.CUBE, (bx, by, f / 2), (ix + 2 * wall, iy + 2 * wall, f), blue)
        add(Marker.CUBE, (bx, by, f + b["divider"][1] / 2), (b["divider"][0], iy, b["divider"][1]), (0.8, 0.83, 0.87))
        for k in (1, -1):
            add(Marker.CUBE, (bx + k * (ix + wall) / 2, by, h / 2), (wall, iy + 2 * wall, h), blue)
            add(Marker.CUBE, (bx, by + k * (iy + wall) / 2, h / 2), (ix, wall, h), blue)
        x, y, deg = self.barrier
        yaw = math.radians(deg)
        add(Marker.CUBE, (x, y, w["size"][2] / 2), w["size"], (0.92, 0.72, 0.10),
            Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2)))
        for name, p in self.poses.items():
            o = OBJECTS[name]
            add(KIND[o["shape"]], (p.position.x, p.position.y, p.position.z - TABLE_H), o["size"], o["rgb"], p.orientation)
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(Scene())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
