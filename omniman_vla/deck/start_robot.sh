#!/usr/bin/env bash
# DECK: one icon starts the whole robot stack over ssh and shows it in this terminal.
ROBOT=${ROBOT:-pion-mm1@192.168.50.151}
MODE=${1:-nav}   # nav or map
REPO=${REPO:-workspaces/nxp_omniman_ws/src}   # relative to the robot's home

echo "Starting the robot ($MODE) in 5 s. Close this window now to cancel."
for i in 5 4 3 2 1; do echo -n "$i "; sleep 1; done; echo

# CAN buses only need to come up once per boot (needs the robot's sudo password).
if ! ssh "$ROBOT" 'ip link show can_base | grep -q "state UP\|UP,LOWER_UP" && ip link show can_arm | grep -q "UP,LOWER_UP"'; then
  echo "CAN is down: running canbus_init.sh (type the robot password)"
  ssh -t "$ROBOT" 'sudo bash ~/canbus_init.sh' || { echo "canbus_init failed"; exit 1; }
else
  echo "CAN already up."
fi

# -tt: Ctrl+C / closing this window reaches the script on the robot.
ssh -tt "$ROBOT" "bash ~/$REPO/omniman_vla/deck/robot_stack.sh $MODE"
