#!/usr/bin/env bash
# DECK: runs the 4th floor trip (building_trip.py) on the robot, shown in this terminal.
# Robot and Navigation (map A4F) must be running, and the robot localised.
ROBOT=${ROBOT:-pion-mm1@10.42.0.1}
REPO=${REPO:-workspaces/nxp_omniman_ws/src}
ROS="export ROS_DOMAIN_ID=67 RMW_IMPLEMENTATION=rmw_zenoh_cpp; source /opt/ros/jazzy/setup.bash; source ~/workspaces/nxp_omniman_ws/install/setup.bash"

ssh "$ROBOT" 'pgrep -f "launch omniman_navigation nav2_launch" >/dev/null' \
  || { echo "Nav2 is not running on the robot. Start the Navigation icon (map A4F) first."; exit 1; }
read -rp "Start the 4th floor trip? The robot will move. (y/N) " OK
[[ "$OK" =~ ^[yY]$ ]] || exit 0
# -tt: Ctrl+C / closing this window reaches the trip on the robot and cancels the goal.
ssh -tt "$ROBOT" "$ROS; ros2 run omniman_vla building_trip.py"
