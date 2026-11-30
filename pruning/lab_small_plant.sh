#!/usr/bin/env bash
# Laboratory small-plant front-end.  This is an explicit command wrapper;
# importing it never connects to or moves the robot.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")" && pwd)
source "$ROOT/activate_agx.sh"
CAMERA="$ROOT/../camera_schedule"

PRUNING_PORT="${PRUNING_PORT:-8766}" bash "$ROOT/workflow.sh" network-check --require-camera

cd "$CAMERA"
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True \
CUDA_VISIBLE_DEVICES="${GPU:-0}" \
"$PYTHON_BIN" multi_plant_mission.py discover --confirm SCAN_HEAD_FOR_MULTI_PLANT
SESSION=$(readlink -f multi_plant_runs/LATEST)
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True \
CUDA_VISIBLE_DEVICES="${GPU:-0}" \
"$PYTHON_BIN" multi_plant_mission.py approach "$SESSION" \
  --confirm MOVE_BASE_TO_SELECTED_PLANT

cd "$ROOT"
bash workflow.sh four-view
bash workflow.sh coarse
bash workflow.sh clean-cloud
bash workflow.sh dual-plan
bash workflow.sh dual-run
bash workflow.sh stow
