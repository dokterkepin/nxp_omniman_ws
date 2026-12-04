#!/usr/bin/env bash
# DECK: zenoh router (pointing at the robot) + joystick, in one terminal.
ROBOT_IP=${ROBOT_IP:-192.168.50.151}
export ROS_DOMAIN_ID=67
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export RCUTILS_COLORIZED_OUTPUT=1
export ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/${ROBOT_IP}:7447\"]"
eval "$("$HOME/.local/bin/micromamba" shell hook -s bash)"
micromamba activate ros_env
set +u
[ -f "$HOME/workspaces/nxp_omniman_ws/install/setup.bash" ] && source "$HOME/workspaces/nxp_omniman_ws/install/setup.bash"
CFG="$HOME/workspaces/nxp_omniman_ws/src/omniman_vla/config/joystick.yaml"

PIDS=()
prefix() { sed -u "s/^/[$1] /"; }
stop_all() { trap '' INT TERM EXIT; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 1; wait 2>/dev/null; exit 0; }
trap stop_all INT TERM EXIT

if pgrep -f rmw_zenohd >/dev/null; then
  echo "[deck] router already running - reusing it"
else
  ros2 run rmw_zenoh_cpp rmw_zenohd > >(prefix router) 2>&1 & PIDS+=($!)
  sleep 3
fi
# Deck pad -> /deck_joy so it never clashes with the robot's own /joy.
ros2 run joy joy_node --ros-args -r __node:=deck_joy_node -r joy:=/deck_joy \
  > >(prefix joy) 2>&1 & PIDS+=($!)
ros2 run teleop_twist_joy teleop_node --ros-args \
  -r joy:=/deck_joy --params-file "$CFG" \
  > >(prefix teleop) 2>&1 & PIDS+=($!)
echo "[deck] router + joystick running. Hold L1 and move the left stick (R1 = turbo)."
wait
