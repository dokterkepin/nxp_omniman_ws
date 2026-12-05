#!/usr/bin/env bash
# DECK: save the map slam_toolbox is building (mapping must be running on the robot).
# Writes <name>.yaml + <name>.pgm into omniman_navigation/maps on the robot.
ROBOT=${ROBOT:-pion-mm1@192.168.50.151}
REPO=${REPO:-workspaces/nxp_omniman_ws/src}
read -rp "Map name (Enter = A4F): " NAME; NAME=${NAME:-A4F}
ssh -tt "$ROBOT" "export ROS_DOMAIN_ID=67 RMW_IMPLEMENTATION=rmw_zenoh_cpp; source /opt/ros/jazzy/setup.bash; source ~/workspaces/nxp_omniman_ws/install/setup.bash; ros2 run nav2_map_server map_saver_cli -f ~/$REPO/omniman_navigation/maps/$NAME && ls -l ~/$REPO/omniman_navigation/maps/$NAME.*"
