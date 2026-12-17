#!/usr/bin/env bash
# DECK: runs a building trip on the robot, shown in this terminal.
#   start_trip.sh a   building A (Navigation on map A4F)
#   start_trip.sh b   building B (Navigation on map A1F)
# The trip waits for Enter before the robot moves.
ROBOT=${ROBOT:-pion-mm1@10.42.0.1}
REPO=${REPO:-workspaces/nxp_omniman_ws/src}
ROS="export ROS_DOMAIN_ID=67 RMW_IMPLEMENTATION=rmw_zenoh_cpp; source /opt/ros/jazzy/setup.bash; source ~/workspaces/nxp_omniman_ws/install/setup.bash"
case "${1:-a}" in
  a) SCRIPT=building_trip.py ;;
  b) SCRIPT=building_b_trip.py ;;
  *) echo "usage: start_trip.sh a|b"; exit 1 ;;
esac
ssh "$ROBOT" 'pgrep -f "launch omniman_navigation nav2_launch" >/dev/null' \
  || { echo "Nav2 is not running on the robot. Start the Navigation icon first."; exit 1; }
# -tt: Enter reaches the trip, and Ctrl+C / closing this window cancels the goal.
ssh -tt "$ROBOT" "$ROS; ros2 run omniman_vla $SCRIPT"
