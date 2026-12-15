#!/bin/bash
# Open the live window on any trained policy (a checkpoint of a training run).
#
#   view_policy.sh <policy> [--task ID] [--num_envs N] [--gpu G] [--display D] [key=value ...]
#
# <policy> is one of:
#   a checkpoint file          ~/IsaacLab/logs/rsl_rl/place_omniarm/v1/model_2499.pt
#   a run folder (latest model) ~/IsaacLab/logs/rsl_rl/pick_omniarm/v4
#   experiment/run             place_omniarm/v1   (relative to ~/IsaacLab/logs/rsl_rl)
#   an experiment (latest run) place_omniarm
# The task is read from the experiment name (pick_omniarm -> Omniarm-Pick-v0); --task overrides it.
# The camera follows --num_envs, so no settings file has to match. Any key=value after the policy is
# passed on as a config override, e.g. env.commands.ee_pose.target_pitch=0.0 for an older run.
set -e
LOGS=$HOME/IsaacLab/logs/rsl_rl
NUM_ENVS=4; GPU=1; DISPLAY_ID=${DISPLAY:-:1}; TASK=""; POLICY=""; EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --task) TASK=$2; shift 2;;
    --num_envs) NUM_ENVS=$2; shift 2;;
    --gpu) GPU=$2; shift 2;;
    --display) DISPLAY_ID=$2; shift 2;;
    -h|--help) sed -n 2,14p "$0"; exit 0;;
    *=*) EXTRA+=("$1"); shift;;
    *) POLICY=$1; shift;;
  esac
done
[ -n "$POLICY" ] || { echo "give a policy: see --help" >&2; exit 1; }

[ -e "$POLICY" ] || POLICY=$LOGS/$POLICY
if [ -d "$POLICY" ]; then
  # an experiment folder holds runs, a run folder holds checkpoints
  if ! ls "$POLICY"/model_*.pt >/dev/null 2>&1; then
    POLICY=$(ls -dt "$POLICY"/*/ | grep -v '/old_' | head -1)
  fi
  POLICY=$(ls "$POLICY"/model_*.pt | sort -V | tail -1)
fi
[ -f "$POLICY" ] || { echo "no checkpoint found: $POLICY" >&2; exit 1; }
POLICY=$(readlink -f "$POLICY")

if [ -z "$TASK" ]; then
  case "$POLICY" in
    */pick_omniarm/*) TASK=Omniarm-Pick-v0;;
    */place_omniarm/*) TASK=Omniarm-Place-v0;;
    */approach_omniarm/*) TASK=Omniarm-Approach-v0;;
    *) echo "cannot tell the task from $POLICY: give --task" >&2; exit 1;;
  esac
fi
echo "task $TASK, checkpoint $POLICY, $NUM_ENVS robots, GPU $GPU"

mkdir -p "$HOME/tmp"
cd "$HOME/IsaacLab"
CUDA_VISIBLE_DEVICES=$GPU TMPDIR=$HOME/tmp DISPLAY=$DISPLAY_ID VIEWER_NUM_ENVS=$NUM_ENVS \
  exec .venv/bin/isaaclab play --rl_library rsl_rl --task "$TASK" --num_envs "$NUM_ENVS" \
  --checkpoint "$POLICY" --visualizer newton "${EXTRA[@]}"
