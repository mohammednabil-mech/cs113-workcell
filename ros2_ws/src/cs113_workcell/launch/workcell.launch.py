"""Gazebo Harmonic + ros2_control + RViz2 for the CS-113 arm in its workcell.

    ros2 launch cs113_workcell workcell.launch.py
    ros2 launch cs113_workcell workcell.launch.py gui:=false rviz:=false     # no windows
    ros2 launch cs113_workcell workcell.launch.py camera:=true               # with the overhead camera
"""
import os
import shlex

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable,
                            Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def paths(*names):
    """The search paths held by these environment variables, as one."""
    return os.pathsep.join(os.environ[n] for n in names if os.environ.get(n))


def generate_launch_description():
    arm = get_package_share_directory("cs113_arm_description")
    cell = get_package_share_directory("cs113_workcell")
    camera = LaunchConfiguration("camera")
    world = PythonExpression(["'", os.path.join(cell, "worlds", "workcell"), "' + ('_camera.sdf' if '", camera,
                              "'.lower() in ('true', '1') else '.sdf')"])
    with open(os.path.join(cell, "config", "workcell.yaml"), encoding="utf-8") as f:
        config = yaml.safe_load(f)

    robot_description = ParameterValue(Command([
        FindExecutable(name="xacro"), " ", shlex.quote(os.path.join(arm, "urdf", "cs113_arm.urdf.xacro")),
        " sim_mode:=gz"]), value_type=str)

    # Gazebo's physics and its window are two programs here. All helper threads of the physics have to meet at every step,
    # so when the pictures are drawn by the processor (no graphics card, as often in WSL), the drawing holds the physics up.
    # The windows therefore get a lower priority ("nice") and at most two drawing threads each.
    low = {"prefix": "nice -n 10", "additional_env": {"LP_NUM_THREADS": "2"}}
    gazebo = ExecuteProcess(cmd=["gz", "sim", "-r", "-s", "-v", "1", world, "--force-version", "8"], name="gazebo",
                            output="screen", on_exit=Shutdown())
    gazebo_window = ExecuteProcess(cmd=["gz", "sim", "-g", "-v", "1", "--force-version", "8"], name="gazebo_window",
                                   output="log", condition=IfCondition(LaunchConfiguration("gui")), on_exit=Shutdown(),
                                   **low)

    state_publisher = Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
                           parameters=[{"robot_description": robot_description, "use_sim_time": True}])

    # the arm's own model puts its base at z = 0, so it is spawned at table height
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", "cs113_workcell", "-topic", "robot_description", "-name", "cs113_arm",
                            "-z", str(config["table"]["height"])])

    topics = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
              "/contacts/barrier@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"]
    for name in config["objects"]:
        topics += [f"/model/{name}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                   f"/contacts/{name}@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"]
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=topics, output="log")

    camera_bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", name="camera_bridge", output="log",
                         condition=IfCondition(camera),
                         parameters=[{"config_file": os.path.join(cell, "config", "camera_bridge.yaml")}])

    controllers = Node(package="controller_manager", executable="spawner", output="screen",
                       arguments=["joint_state_broadcaster", "arm_controller", "gripper_controller",
                                  "--controller-manager", "/controller_manager",
                                  "--controller-manager-timeout", "120", "--switch-timeout", "60"])

    # these two do not use simulated time: /clock comes 1000 times per second, too much for a Python program
    scene = Node(package="cs113_workcell", executable="cell_scene.py", output="log")
    dynamics = Node(package="cs113_workcell", executable="cell_dynamics.py", output="log")
    rviz = Node(package="rviz2", executable="rviz2", output="log", condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=["-d", os.path.join(cell, "rviz", "workcell.rviz")], parameters=[{"use_sim_time": True}],
                prefix=low["prefix"],                           # xcb: WSLg draws duplicate 3D views without it
                additional_env={"QT_QPA_PLATFORM": "xcb", **low["additional_env"]})

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Open the Gazebo window"),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz2"),
        DeclareLaunchArgument("camera", default_value="false", description="Add the overhead camera"),
        SetEnvironmentVariable("GZ_IP", "127.0.0.1"),           # WSL: without it the robot may never spawn
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", paths("GZ_SIM_SYSTEM_PLUGIN_PATH", "LD_LIBRARY_PATH")),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", paths("GZ_SIM_RESOURCE_PATH") + os.pathsep + os.path.dirname(arm)),
        gazebo, gazebo_window, bridge, camera_bridge, state_publisher, spawn, scene, dynamics, rviz,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
    ])
