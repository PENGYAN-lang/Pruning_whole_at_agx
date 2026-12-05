#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/activate_agx.sh"
set -u
mode=${1:-lab-small-plant}
shift || true
camera=$CAMERA_SCHEDULE_ROOT
export AGX_LAB_FRONT_PLANT=1
export PYTORCH_CUDA_ALLOC_CONF=${PYTORCH_CUDA_ALLOC_CONF:-expandable_segments:True}
case "$mode" in
  lab-small-plant)
    exec "$PYTHON_BIN" "$PRUNING_ROOT/local/g38/lab_plant.py" "$@"
    ;;
  lab-small-plant-discover)
    [[ $# == 1 && $1 == SCAN_HEAD_FOR_MULTI_PLANT ]] || { echo 'Expected SCAN_HEAD_FOR_MULTI_PLANT' >&2; exit 2; }
    bash "$PRUNING_ROOT/workflow.sh" camera-start
    runtime=/home/corenetic/pruning_runtime
    "$PYTHON_BIN" "$camera/robot_ftp.py" \
      put "$camera/head_frame_remote.py" "$runtime/head_frame_remote.py" \
      put "$camera/visual_base_step_remote.py" "$runtime/lab_visual_base_step_remote.py" \
      put "$camera/fixed_next_plant_remote.py" "$runtime/lab_agx_travel_profile.py"
    set -- discover --confirm "$1"
    ;;
  lab-small-plant-approach)
    [[ $# == 2 && $2 == MOVE_BASE_TO_SELECTED_PLANT ]] || { echo 'Expected SESSION MOVE_BASE_TO_SELECTED_PLANT' >&2; exit 2; }
    session=$1
    if [[ $session == LATEST ]]; then session=$(readlink -e "$camera/multi_plant_runs/LATEST"); fi
    [[ -f "$session/session.json" ]] || { echo "Missing head discovery session: $session" >&2; exit 1; }
    set -- approach "$session" --confirm "$2"
    ;;
  *) exit 2 ;;
esac
exec "$PYTHON_BIN" "$PRUNING_ROOT/local/g38/log_step.py" "$mode" -- \
  "$PYTHON_BIN" "$camera/multi_plant_mission.py" "$@" --aim "$AIM_URL"
