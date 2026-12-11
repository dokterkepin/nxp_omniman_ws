#!/usr/bin/env bash
# DECK: save where the robot is now as a named place in omniman_vla/config/poses.yaml
# on the robot. Navigation must be running on the map the place belongs to.
ROBOT=${ROBOT:-pion-mm1@10.42.0.1}
REPO=${REPO:-workspaces/nxp_omniman_ws/src}
ROS="export ROS_DOMAIN_ID=67 RMW_IMPLEMENTATION=rmw_zenoh_cpp; source /opt/ros/jazzy/setup.bash; source ~/workspaces/nxp_omniman_ws/install/setup.bash"
PLACES=$(ssh "$ROBOT" "grep -oE '^[A-Za-z0-9_]+:' ~/$REPO/omniman_vla/config/poses.yaml" | tr -d ':')
echo "Places on the robot (a number overwrites that place):"; i=1; for p in $PLACES; do echo "  $i) $p"; i=$((i+1)); done
echo "  n) new place"
while true; do
  read -rp "Number, or n for a new name: " CHOICE
  if [[ "$CHOICE" =~ ^[0-9]+$ ]]; then
    NAME=$(echo "$PLACES" | sed -n "${CHOICE}p")
    [ -z "$NAME" ] && { echo "No place number $CHOICE."; continue; }
    read -rp "Overwrite $NAME with where the robot is now? (y/N) " OK; [[ "$OK" =~ ^[yY]$ ]] && break
  elif [[ "$CHOICE" =~ ^[nN]$ ]]; then
    read -rp "New place name (letters, numbers and _ only, e.g. a4f_elevator): " NAME
    [[ "$NAME" =~ ^[A-Za-z0-9_]+$ ]] && break
    echo "Use only letters, numbers and _ (no spaces or -)."
  fi
done
ssh -tt "$ROBOT" "$ROS; python3 ~/$REPO/omniman_vla/deck/save_place.py $NAME"
