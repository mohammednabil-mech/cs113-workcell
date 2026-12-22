#!/usr/bin/env bash
# One-time setup in WSL Ubuntu 24.04 with ROS 2 Jazzy:  bash setup.sh
# Builds the workspace in this folder and adds the command "cell".
set -e
target=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy was not found in /opt/ros/jazzy." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash

missing=()
for package in ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
               ros-jazzy-xacro ros-jazzy-rviz2 python3-colcon-common-extensions python3-numpy python3-yaml python3-matplotlib python3-opencv; do
    dpkg -s "$package" >/dev/null 2>&1 || missing+=("$package")
done
if (( ${#missing[@]} )); then
    echo "Installing: ${missing[*]}"
    sudo apt-get update && sudo apt-get install -y "${missing[@]}"
fi

cd "$target/ros2_ws"
colcon build --symlink-install

line="alias cell='$target/cell.sh'"
grep -qxF "$line" ~/.bashrc || echo "$line" >> ~/.bashrc
echo
echo "Ready. Open a new terminal and type:  cell sim"
echo "Then in a second terminal:            cell all"
