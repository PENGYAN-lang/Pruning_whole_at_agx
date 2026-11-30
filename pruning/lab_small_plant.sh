#!/usr/bin/env bash
# Laboratory small-plant front-end.  This is an explicit command wrapper;
# importing it never connects to or moves the robot.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")" && pwd)
source "$ROOT/activate_agx.sh"
CAMERA="$ROOT/../camera_schedule"

coarse_profile=--coarse-original
for arg in "$@"; do
  case "$arg" in
    --coarse-fast|--coarse-original) coarse_profile="$arg" ;;
    *) echo "Usage: bash workflow.sh lab-small-plant [--coarse-fast|--coarse-original]" >&2; exit 2 ;;
  esac
done

PRUNING_PORT="${PRUNING_PORT:-8766}" bash "$ROOT/workflow.sh" network-check --require-camera

bash "$ROOT/workflow.sh" lab-small-plant-discover SCAN_HEAD_FOR_MULTI_PLANT
bash "$ROOT/workflow.sh" lab-small-plant-approach LATEST MOVE_BASE_TO_SELECTED_PLANT

cd "$ROOT"
bash workflow.sh four-view
bash workflow.sh coarse "$coarse_profile"
bash workflow.sh clean-cloud
bash workflow.sh dual-plan
bash workflow.sh dual-run
bash workflow.sh stow
