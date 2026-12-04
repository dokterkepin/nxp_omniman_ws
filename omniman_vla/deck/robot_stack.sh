#!/usr/bin/env bash
# Runs ON THE ROBOT (started over ssh by deck/start_robot.sh).
# Starts the zenoh router, the robot launch and Nav2, prints everything with a
# [router] / [robot] / [nav2] prefix. Ctrl+C stops only what this script started.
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

start router "rmw_zenohd" ros2 run rmw_zenoh_cpp rmw_zenohd
sleep 3
start robot "launch omniman_vla nxp_omniman_launch" ros2 launch omniman_vla nxp_omniman_launch.py
sleep 8
start nav2 "launch omniman_navigation nav2_launch" ros2 launch omniman_navigation nav2_launch.py
echo "[stack] all started. Ctrl+C here stops what this script started."
wait
