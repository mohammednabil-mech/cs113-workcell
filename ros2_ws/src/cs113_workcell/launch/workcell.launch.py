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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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

    gz_flags = PythonExpression(["'-r -v 1 ' if '", LaunchConfiguration("gui"),
                                 "'.lower() in ('true', '1') else '-r -s -v 1 '"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": [gz_flags, "'", world, "'"], "on_exit_shutdown": "true"}.items())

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

    scene = Node(package="cs113_workcell", executable="cell_scene.py", output="log",
                 parameters=[{"use_sim_time": True}])
    dynamics = Node(package="cs113_workcell", executable="cell_dynamics.py", output="log",
                    parameters=[{"use_sim_time": True}])
    rviz = Node(package="rviz2", executable="rviz2", output="log", condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=["-d", os.path.join(cell, "rviz", "workcell.rviz")], parameters=[{"use_sim_time": True}],
                additional_env={"QT_QPA_PLATFORM": "xcb"})      # WSLg draws duplicate 3D views without this

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Open the Gazebo window"),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz2"),
        DeclareLaunchArgument("camera", default_value="false", description="Add the overhead camera"),
        SetEnvironmentVariable("GZ_IP", "127.0.0.1"),           # WSL: without it the robot may never spawn
        gazebo, bridge, camera_bridge, state_publisher, spawn, scene, dynamics, rviz,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
    ])
