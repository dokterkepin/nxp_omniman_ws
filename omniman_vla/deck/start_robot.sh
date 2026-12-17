#!/usr/bin/env bash
# DECK: starts one part of the robot stack over ssh (robot | nav | map), shown in this terminal.
ROBOT=${ROBOT:-pion-mm1@10.42.0.1}
MODE=${1:-robot}   # robot, nav or map
MAP=${2:-}       # map name for nav mode; empty = ask
REPO=${REPO:-workspaces/nxp_omniman_ws/src}   # relative to the robot's home

if [ "$MODE" = nav ] && [ -z "$MAP" ]; then
  LAST_FILE="$HOME/.omniman_last_map"; LAST=$(cat "$LAST_FILE" 2>/dev/null || echo A4F)
  MAPS=$(ssh "$ROBOT" "ls ~/$REPO/omniman_navigation/maps/*.yaml 2>/dev/null" | xargs -n1 basename 2>/dev/null | sed 's/\.yaml$//' | grep -v _keepout)
  echo "Maps on the robot:"; i=1; for m in $MAPS; do echo "  $i) $m$([ "$m" = "$LAST" ] && echo "   <- last")"; i=$((i+1)); done
  read -rp "Map number (Enter = $LAST): " CHOICE
  if [[ "$CHOICE" =~ ^[0-9]+$ ]]; then MAP=$(echo "$MAPS" | sed -n "${CHOICE}p"); else MAP=${CHOICE:-$LAST}; fi
  [ -z "$MAP" ] && { echo "No such map."; exit 1; }
  echo "$MAP" > "$LAST_FILE"
fi

if [ "$MODE" = robot ]; then
echo "Starting the robot in 5 s. Close this window now to cancel."
for i in 5 4 3 2 1; do echo -n "$i "; sleep 1; done; echo

# CAN buses only need to come up once per boot (needs the robot's sudo password).
if ! ssh "$ROBOT" 'ip link show can_base | grep -q "state UP\|UP,LOWER_UP" && ip link show can_arm | grep -q "UP,LOWER_UP"'; then
  echo "CAN is down: running canbus_init.sh (type the robot password)"
  ssh -t "$ROBOT" 'sudo bash ~/canbus_init.sh' || { echo "canbus_init failed"; exit 1; }
else
  echo "CAN already up."
fi
fi

# -tt: Ctrl+C / closing this window reaches the script on the robot.
ssh -tt "$ROBOT" "bash ~/$REPO/omniman_vla/deck/robot_stack.sh $MODE $MAP"
