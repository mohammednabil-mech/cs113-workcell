#!/usr/bin/env bash
# CS-113 workcell commands for ROS 2 Jazzy / Gazebo Harmonic.  setup.sh adds the alias "cell".
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")

usage() {
    cat <<'HELP'
CS-113 workcell: arm on a table, one bin, six objects, ten tasks

  cell sim                  terminal 1: start Gazebo and RViz2, wait until the arm stands still
  cell all                  terminal 2: run the ten tasks one after another, then print a summary

   1  cell home             every joint moves; asked and measured angles are compared
   2  cell pick [OBJECT]    one object into the bin
   3  cell clear            all six objects into the bin
   4  cell sort             boxes to one side of the bin, round parts to the other
   5  cell stack            tower of the three cubes
   6  cell point X Y [OBJ]  pick from the point you type, for example: cell point 0.20 -0.18
   7  cell find [OBJECT]    find an object where it is now (drag it in Gazebo, or let the task move it)
   8  cell line             straight 30 cm line, with the measured error
   9  cell avoid [OBJECT]   carry an object over a barrier that blocks the way
  10  cell report [OBJECT]  torque, grip force and friction: table, CSV file and plot
      (the numbers work too: cell 5 = cell stack)

  cell sim camera           terminal 1, instead of "cell sim": the same workcell with a camera above the table
  cell find camera [N]      find all objects with the camera and compare with Gazebo (N: that many random layouts)
  cell pick camera [OBJECT] pick an object where the camera sees it
  cell sort camera          sort all objects by the shape that the camera sees

  cell reset                all objects back to their start positions
  cell where                live position of every object
  cell rest                 arm straight up, gripper closed
  cell dynamics             live torque, contact and friction table (Ctrl+C stops it)
  cell rviz                 open RViz2 again if you closed it

Objects: cube_red cube_orange cube_yellow cylinder_blue cylinder_purple ball_green (short names work: red, ball)
Points: metres from the arm's centre, x forward, y left. Reach 0.24 to 0.31 m.
HELP
}

command=${1:-help}
if (( $# )); then shift; fi
case "$command" in
    help|-h|--help) usage; exit 0 ;;
    sim|all|home|pick|clear|sort|stack|point|find|line|avoid|report|reset|where|rest|dynamics|rviz) ;;
    [1-9]|10) ;;
    *) echo "Unknown command: $command" >&2; usage >&2; exit 2 ;;
esac

workspace=${CS113_CELL_WS:-$root/ros2_ws}
if [[ ! -f "$workspace/install/setup.bash" ]]; then
    echo "The workcell is not built yet. Run setup.sh first (see README.md)." >&2
    exit 1
fi
source "$workspace/install/setup.bash" || exit 1
export GZ_IP=127.0.0.1
export OPENBLAS_NUM_THREADS=1            # small matrices only: extra threads just load the processor
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-SHM}

scripts=$workspace/install/cs113_workcell/lib/cs113_workcell
case "$command ${1:-}" in
    "sim camera")               shift; set -- camera:=true "$@" ;;
    "find camera"|"7 camera")   shift; exec python3 "$scripts/cell_camera.py" find "$@" ;;
    "pick camera"|"2 camera")   shift; exec python3 "$scripts/cell_camera.py" pick "$@" ;;
    "sort camera"|"4 camera")   shift; exec python3 "$scripts/cell_camera.py" sort "$@" ;;
esac

case "$command" in
    sim)      exec ros2 launch cs113_workcell workcell.launch.py "$@" ;;
    dynamics) exec ros2 topic echo --field data /dynamics/table ;;
    rviz)     QT_QPA_PLATFORM=xcb exec rviz2 -d "$workspace/install/cs113_workcell/share/cs113_workcell/rviz/workcell.rviz" \
                  --ros-args -p use_sim_time:=true ;;
    *)        exec python3 "$scripts/cell_tasks.py" "$command" "$@" ;;
esac
