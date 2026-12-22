#!/usr/bin/env python3
"""Write worlds/workcell.sdf and worlds/workcell_camera.sdf (the same cell with the camera) from config/workcell.yaml."""
import math
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parent.parent
C = yaml.safe_load((PKG / "config" / "workcell.yaml").read_text())
H = C["table"]["height"]
CAMERA = "0.86 -0.56 1.36 0 0.46 2.56"            # x y z roll pitch yaw of the Gazebo view
GREY, WOOD, BLUE = (0.25, 0.26, 0.29), (0.72, 0.56, 0.40), (0.20, 0.34, 0.52)


def material(rgb):
    c = " ".join(f"{v:g}" for v in rgb)
    return (f"<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>"
            "<specular>0.15 0.15 0.15 1</specular></material>")


def geometry(shape, size):
    if shape == "box":
        return "<box><size>%g %g %g</size></box>" % tuple(size)
    if shape == "cylinder":
        return f"<cylinder><radius>{size[0] / 2:g}</radius><length>{size[2]:g}</length></cylinder>"
    return f"<sphere><radius>{size[0] / 2:g}</radius></sphere>"


def part(name, centre, size, rgb, collide=True):
    """A box fixed in the current link."""
    pose = "<pose>%g %g %g 0 0 0</pose>" % tuple(centre)
    g = f"<geometry>{geometry('box', size)}</geometry>"
    out = f'<visual name="{name}_v">{pose}{g}{material(rgb)}</visual>'
    if collide:
        out = f'<collision name="{name}">{pose}{g}</collision>' + out
    return "      " + out + "\n"


def static(name, pose, parts, extra=""):
    return (f'  <model name="{name}">\n    <static>true</static>\n'
            f'    <pose>%g %g %g 0 0 %g</pose>\n    <link name="link">\n' % tuple(pose)
            + "".join(parts) + extra + "    </link>\n  </model>\n")


def contact_sensor(name, collision, rate=15):
    return (f'      <sensor name="contact" type="contact"><always_on>true</always_on><update_rate>{rate}</update_rate>'
            f"<contact><collision>{collision}</collision><topic>/contacts/{name}</topic></contact></sensor>\n")


def table():
    t = C["table"]
    (sx, sy), (cx, cy), top, leg = t["size"], t["centre"], t["top"], t["leg"]
    parts = [part("top", (cx, cy, -top / 2), (sx, sy, top), WOOD)]
    for i, (a, b) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        parts.append(part(f"leg{i}", (cx + a * (sx - leg) / 2, cy + b * (sy - leg) / 2, -(H + top) / 2),
                          (leg, leg, H - top), GREY))
    s = C["stack_pad"]
    parts.append(part("stack_pad", (*s["centre"], 0.0003), (s["size"], s["size"], 0.0006), (0.93, 0.93, 0.90), False))
    return static("table", (0, 0, H, 0), parts)


def bin_():
    b = C["bin"]
    (ix, iy), w, f, h = b["inner"], b["wall"], b["floor"], b["height"]
    dt, dh = b["divider"]
    parts = [part("floor", (0, 0, f / 2), (ix + 2 * w, iy + 2 * w, f), BLUE),
             part("divider", (0, 0, f + dh / 2), (dt, iy, dh), (0.80, 0.83, 0.87))]
    for s, n in ((1, "p"), (-1, "n")):
        parts.append(part(f"wall_x{n}", (s * (ix + w) / 2, 0, h / 2), (w, iy + 2 * w, h), BLUE))
        parts.append(part(f"wall_y{n}", (0, s * (iy + w) / 2, h / 2), (ix, w, h), BLUE))
    return static("bin", (*b["centre"], H, 0), parts)


def barrier():
    b = C["barrier"]
    x, y, a = b["parked"]
    return static("barrier", (x, y, H + b["size"][2] / 2, math.radians(a)),
                  [part("c", (0, 0, 0), b["size"], (0.92, 0.72, 0.10))], contact_sensor("barrier", "c", 100))


def camera():
    """Colour and depth camera on a stand, looking straight down (picture: up = +x, left = +y)."""
    c = C["camera"]
    (x, y, z), (px, py), (w, h) = c["position"], c["post"], c["image"]
    top, t = z + 0.06, 0.03
    parts = [part("foot", (px, py, 0.005), (0.10, 0.06, 0.01), GREY),
             part("post", (px, py, top / 2), (t, t, top), GREY),
             part("arm", ((px + x) / 2, (py + y) / 2, top), (abs(x - px) + t, abs(y - py) + t, t), GREY),
             part("body", (x, y, z + 0.03), (0.03, 0.09, 0.03), (0.10, 0.10, 0.12))]
    sensor = f"""      <sensor name="rgbd" type="rgbd_camera">
        <pose>{x} {y} {z} 0 {math.pi / 2:.8f} 0</pose><topic>camera</topic><update_rate>{c['rate']}</update_rate>
        <camera><horizontal_fov>{math.radians(c['fov']):.6f}</horizontal_fov>
          <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image><clip><near>0.1</near><far>3</far></clip>
          <noise><type>gaussian</type><mean>0</mean><stddev>{c['noise']}</stddev></noise></camera>
      </sensor>
"""
    return static("camera", (0, 0, H, 0), parts, sensor)


def inertia(shape, size, m):
    x, y, z = size
    if shape == "box":
        return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12
    if shape == "cylinder":
        i = m * (3 * (x / 2) ** 2 + z * z) / 12
        return i, i, m * (x / 2) ** 2 / 2
    return (0.4 * m * (x / 2) ** 2,) * 3


def movable(name, o):
    g = f"<geometry>{geometry(o['shape'], o['size'])}</geometry>"
    r, a = o["home"][0], math.radians(o["home"][1])
    i = "<ixx>%.3e</ixx><iyy>%.3e</iyy><izz>%.3e</izz>" % inertia(o["shape"], o["size"], o["mass"])
    # a real ball stops rolling; the physics engine has no rolling friction, so it gets air drag instead
    decay = "<velocity_decay><linear>0.5</linear><angular>4</angular></velocity_decay>" if o["shape"] == "sphere" else ""
    return f"""  <model name="{name}">
    <pose>{r * math.cos(a):.4f} {r * math.sin(a):.4f} {H + o['size'][2] / 2:.4f} 0 0 0</pose>
    <link name="link">
      <inertial><mass>{o['mass']}</mass><inertia>{i}<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>{decay}
      <collision name="c">{g}<surface><friction><ode><mu>{C['friction']}</mu><mu2>{C['friction']}</mu2></ode></friction>
        <contact><ode><kp>1000000</kp><kd>100</kd><min_depth>0.001</min_depth></ode></contact></surface></collision>
      <visual name="v">{g}{material(o['rgb'])}</visual>
{contact_sensor(name, 'c')}    </link>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions><odom_publish_frequency>10</odom_publish_frequency>
      <odom_frame>world</odom_frame><robot_base_frame>{name}</robot_base_frame>
    </plugin>
  </model>
"""


def gui():
    """Gazebo window: the camera close to the table, and only the tools that the demo needs."""
    def plugin(filename, props, body="", title=""):
        p = "".join(f'<property type="{t}" key="{k}">{v}</property>' for k, t, v in props)
        return f'    <plugin filename="{filename}" name="{title or filename}"><gz-gui>{f'<title>{title}</title>' if title else ''}{p}{body}\n    </plugin>\n'
    bar = [("showTitleBar", "bool", "false")]
    hidden = bar + [("resizable", "bool", "false"), ("width", "double", 5), ("height", "double", 5), ("state", "string", "floating")]

    def corner(side, width, height):
        return (bar + [("resizable", "bool", "false"), ("width", "double", width), ("height", "double", height),
                       ("z", "double", 1), ("state", "string", "floating")],
                f'<anchors target="3D View"><line own="{side}" target="{side}"/><line own="bottom" target="bottom"/></anchors></gz-gui>')
    out = plugin("MinimalScene", bar + [("state", "string", "docked")],
                 "</gz-gui><engine>ogre2</engine><scene>scene</scene><ambient_light>0.6 0.6 0.6</ambient_light>"
                 f"<background_color>0.90 0.92 0.95</background_color><camera_pose>{CAMERA}</camera_pose>", "3D View")
    for name in ("EntityContextMenuPlugin", "GzSceneManager", "InteractiveViewControl", "CameraTracking", "MarkerManager",
                 "SelectEntities", "VisualizationCapabilities"):
        out += plugin(name, hidden, "</gz-gui>")
    props, anchors = corner("left", 120, 72)
    out += plugin("WorldControl", props, anchors + "<play_pause>true</play_pause><step>true</step><use_event>true</use_event>")
    props, anchors = corner("right", 290, 110)
    out += plugin("WorldStats", props, anchors + "<sim_time>true</sim_time><real_time_factor>true</real_time_factor>")
    out += plugin("TransformControl", bar + [("resizable", "bool", "false"), ("x", "double", 0), ("y", "double", 0), ("width", "double", 250),
                                             ("height", "double", 50), ("state", "string", "floating"),
                                             ("cardBackground", "string", "#777777")], "</gz-gui>")
    return '  <gui fullscreen="0">\n' + out + "  </gui>\n"


def world(with_camera=False):
    sensors = ('  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
               "<render_engine>ogre2</render_engine></plugin>\n") if with_camera else ""
    return f"""<?xml version="1.0"?>
<!-- GENERATED by scripts/make_world.py from config/workcell.yaml. World origin = floor; table top at z = {H}. -->
<sdf version="1.9">
<world name="cs113_workcell">
  <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
{sensors}  <gravity>0 0 -9.81</gravity>
{gui()}  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.90 0.92 0.95 1</background><shadows>true</shadows></scene>
  <light type="directional" name="sun">
    <cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.85 0.85 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.25 -0.9</direction>
  </light>
  <model name="ground_plane"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>{material((0.80, 0.81, 0.83))}</visual>
  </link></model>
{table()}{bin_()}{barrier()}{camera() if with_camera else ''}{''.join(movable(n, o) for n, o in C['objects'].items())}</world>
</sdf>
"""


if __name__ == "__main__":
    for name, with_camera in (("workcell.sdf", False), ("workcell_camera.sdf", True)):
        out = PKG / "worlds" / name
        out.write_text(world(with_camera), encoding="utf-8", newline="\n")
        print("wrote", out)
