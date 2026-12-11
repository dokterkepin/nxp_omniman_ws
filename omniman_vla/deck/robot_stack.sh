#!/usr/bin/env bash
# Runs ON THE ROBOT (started over ssh by deck/start_robot.sh).
# usage: robot_stack.sh [robot|nav|map] [MAP]
#   robot: router + robot launch (start once, leave running)
#   nav:   Nav2 on maps/MAP.yaml only (restart this to change map)
#   map:   slam_toolbox only (Nav2 must NOT run: both publish map->odom)
# Prints everything with a [router] / [robot] / [nav2] / [slam] prefix.
# Ctrl+C stops only what this script started.
MODE=${1:-robot}
MAP=${2:-A4F}
MAPFILE="$HOME/workspaces/nxp_omniman_ws/src/omniman_navigation/maps/$MAP.yaml"
export ROS_DOMAIN_ID=67
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export RCUTILS_COLORIZED_OUTPUT=1
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/workspaces/nxp_omniman_ws/install/setup.bash"

PIDS=()
prefix() { sed -u "s/^/[$1] /"; }

# set -m: every background job gets its own process group and normal Ctrl+C handling.
# (Without it, bash makes background jobs ignore SIGINT, so they would survive.)
set -m
stop_all() {
  trap '' INT TERM HUP EXIT
  echo "[stack] stopping what this script started..."
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 4
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null; done
  exit 0
}
trap stop_all INT TERM HUP EXIT

start() {  # name, pattern already running?, command...
  local name=$1 pattern=$2; shift 2
  if pgrep -f "$pattern" >/dev/null; then
    echo "[stack] $name already running - not starting a second copy"
    return
  fi
  echo "[stack] starting $name"
  "$@" > >(prefix "$name") 2>&1 &
  PIDS+=($!)
}

need_robot() {
  pgrep -f "launch omniman_vla nxp_omniman_launch" >/dev/null || {
    echo "[stack] The robot is not running. Start the Robot icon first."; exit 1; }
}

case "$MODE" in
  robot)
    start router "rmw_zenohd" ros2 run rmw_zenoh_cpp rmw_zenohd
    sleep 3
    start robot "launch omniman_vla nxp_omniman_launch" ros2 launch omniman_vla nxp_omniman_launch.py
    echo "[stack] robot up. Leave this window open. Use the Navigation or Mapping icon next."
    ;;
  map)
    need_robot
    # Nav2 (AMCL) and slam_toolbox both publish map->odom: never run together.
    pgrep -f "launch omniman_navigation nav2_launch" >/dev/null && { echo "[stack] Nav2 is running - stop it first."; exit 1; }
    start slam "launch omniman_navigation slam_launch" ros2 launch omniman_navigation slam_launch.py
    echo "[stack] MAPPING: drive with the pad, then run the Save Map icon."
    ;;
  nav)
    need_robot
    pgrep -f "launch omniman_navigation slam_launch" >/dev/null && { echo "[stack] slam_toolbox is running - stop it first."; exit 1; }
    [ -f "$MAPFILE" ] || { echo "[stack] map not found: $MAPFILE"; exit 1; }
    echo "[stack] Nav2 map: $MAP"
    start nav2 "launch omniman_navigation nav2_launch" ros2 launch omniman_navigation nav2_launch.py map:="$MAPFILE"
    echo "[stack] Nav2 up. Ctrl+C stops only Nav2; press Enter to pick another map."
    ;;
  *) echo "usage: robot_stack.sh [robot|nav|map] [MAP]"; exit 1;;
esac
wait
