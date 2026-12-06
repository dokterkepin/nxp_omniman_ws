#!/usr/bin/env bash
# DECK: save the map slam_toolbox is building (mapping must be running on the robot).
# Writes <name>.yaml + <name>.pgm into omniman_navigation/maps on the robot.
ROBOT=${ROBOT:-pion-mm1@10.42.0.1}
REPO=${REPO:-workspaces/nxp_omniman_ws/src}
MAPS=$(ssh "$ROBOT" "ls ~/$REPO/omniman_navigation/maps/*.yaml 2>/dev/null" | xargs -n1 basename 2>/dev/null | sed 's/\.yaml$//' | grep -v _keepout)
echo "Maps on the robot (a number overwrites that map):"; i=1; for m in $MAPS; do echo "  $i) $m"; i=$((i+1)); done
echo "  n) new map"
while true; do
  read -rp "Number, or n for a new name: " CHOICE
  if [[ "$CHOICE" =~ ^[0-9]+$ ]]; then
    NAME=$(echo "$MAPS" | sed -n "${CHOICE}p")
    [ -z "$NAME" ] && { echo "No map number $CHOICE."; continue; }
    read -rp "Overwrite $NAME? (y/N) " OK; [[ "$OK" =~ ^[yY]$ ]] && break
  elif [[ "$CHOICE" =~ ^[nN]$ ]]; then
    read -rp "New map name (letters, numbers, - and _ only): " NAME
    [[ "$NAME" =~ ^[A-Za-z0-9_-]+$ ]] && break
    echo "Use only letters, numbers, - and _ (no spaces)."
  fi
done
echo "Saving as $NAME"
ssh -tt "$ROBOT" "export ROS_DOMAIN_ID=67 RMW_IMPLEMENTATION=rmw_zenoh_cpp; source /opt/ros/jazzy/setup.bash; source ~/workspaces/nxp_omniman_ws/install/setup.bash; ros2 run nav2_map_server map_saver_cli -f ~/$REPO/omniman_navigation/maps/$NAME && ls -l ~/$REPO/omniman_navigation/maps/$NAME.*"
