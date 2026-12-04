#!/usr/bin/env bash
# DECK: zenoh router (pointing at the robot) + joy_node, in one terminal.
ROBOT_IP=${ROBOT_IP:-192.168.50.151}
# ROS env, ros_env and the workspace come from ~/.bashrc (icon runs bash -i).

PIDS=()
prefix() { sed -u "s/^/[$1] /"; }
# set -m: every background job gets its own process group and normal Ctrl+C handling.
# (Without it, bash makes background jobs ignore SIGINT, so they would survive.)
set -m
stop_all() {
  trap '' INT TERM HUP EXIT
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null; done
  exit 0
}
trap stop_all INT TERM HUP EXIT

if pgrep -f rmw_zenohd >/dev/null; then
  echo "[deck] router already running - reusing it"
else
  # Only the router connects to the robot; local nodes talk to this router.
  ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/${ROBOT_IP}:7447\"]" \
    ros2 run rmw_zenoh_cpp rmw_zenohd > >(prefix router) 2>&1 & PIDS+=($!)
  sleep 3
fi
# Deck pad -> /joy. The robot's own teleop_twist_joy (joystick.yaml) turns it into /cmd_vel.
ros2 run joy joy_node > >(prefix joy) 2>&1 & PIDS+=($!)
echo "[deck] router + joystick running. Hold L1 and move the left stick (R1 = turbo)."
wait
