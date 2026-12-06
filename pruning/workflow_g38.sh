#!/usr/bin/env bash
# Compute-only helpers matching 剪枝完整流程.pdf. Motion remains explicit in the runbook.
set -eo pipefail
export PRUNING_COMMAND_STARTED_AT="$EPOCHREALTIME"
source "$(dirname "$0")/activate_agx.sh"
PRUNING_ROOT_ABS=$(readlink -f "${PRUNING_ROOT:?}")
pruning_refresh_robot_network() {
  if [[ "${PRUNING_ROBOTLIB_BACKEND:-}" == x86 && -z "${CORAL_X86_PASSWORD:-}" ]]; then
    "$PYTHON_BIN" "$GRASPGENX_ROOT/scripts/ee_pose/greenhouse_servoj_transport.py" --probe >/dev/null 2>&1
  else
    "$PYTHON_BIN" "$CAMERA_SCHEDULE_ROOT/robot.py" -- hostname >/dev/null 2>&1
  fi
}
model_input_current() {
  if [[ "${PRUNING_CAPTURE_LOCAL:-0}" == 1 ]]; then
    readlink -f "${PRUNING_MODEL_INPUT_ROOT:?}/$1" || true
  else
    ssh -o BatchMode=yes -o ConnectTimeout=10 coral-x86 "readlink -f /home/corenetic/pruning_data/model_inputs/$1"
  fi
}
model_input_source() {
  if [[ "${PRUNING_CAPTURE_LOCAL:-0}" == 1 ]]; then
    printf '%s\n' "${PRUNING_MODEL_INPUT_ROOT:?}/$1"
  else
    printf '%s\n' "coral-x86:/home/corenetic/pruning_data/model_inputs/$1"
  fi
}
cd "$PRUNING_ROOT_ABS"
mode="${1:-help}"
if [ "$#" -gt 0 ]; then shift; fi
case "$mode" in
  coarse|auto-plant|auto-plant-avoidance|auto-plant-row-right|auto-plant-row-left)
    source "$PRUNING_ROOT_ABS/local/g38/coarse_profiles.sh"
    pruning_parse_coarse_profile "$@"
    set -- "${PRUNING_PROFILE_ARGS[@]}"
    ;;
esac
# Paired post-coarse branch processing is explicit. Existing left/right
# commands and the coarse/clean-cloud implementations stay intact.
case "$mode" in
  auto-plant)
    # Normal automatic experiments stay on the proven no-environment-collision
    # path.  Avoidance is opt-in through auto-plant-avoidance only.
    unset DUAL_USE_ENVIRONMENT
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/automatic_plant.py" "$@"
    ;;
  auto-plant-avoidance)
    export DUAL_USE_ENVIRONMENT=1
    echo "Camera-only environment avoidance enabled; six-view and grasp motion remain unchanged." >&2
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/automatic_plant.py" "$@"
    ;;
  auto-plant-row-right|auto-plant-row-left)
    row_route=right-first
    [[ "$mode" == auto-plant-row-left ]] && row_route=left-first
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/automatic_plant.py" "$@" --row-route "$row_route"
    ;;
  lab-small-plant|lab-small-plant-discover|lab-small-plant-approach)
    exec bash "$PRUNING_ROOT_ABS/lab_small_plant.sh" "$mode" "$@"
    ;;
  fixed-next-plant)
    cd "$CAMERA_SCHEDULE_ROOT"
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" fixed-next-plant -- bash robot_ops.sh fixed-next-plant "$@"
    ;;
  row-transition)
    cd "$CAMERA_SCHEDULE_ROOT"
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" row-transition -- bash robot_ops.sh row-transition "$@"
    ;;
  fixed-turn)
    cd "$CAMERA_SCHEDULE_ROOT"
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" fixed-turn -- bash robot_ops.sh fixed-turn "$@"
    ;;
  travel-stow)
    # Release any held branch before retracting both arms for base travel.
    "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" travel-release -- \
      "$PYTHON_BIN" "$GRASPGENX_ROOT/scripts/ee_pose/gripper.py" both open
    # Stow uses the native one-call 19-joint servoJ API at the configured high
    # rate (100 Hz by default, matching dual-run). This avoids
    # serial head/trunk/arm RPCs that reduced the old route to roughly 14 Hz.
    export PRE_CAMERA_SERVOJ_HZ="${STOW_SERVOJ_HZ:-100}"
    export PRE_CAMERA_SERVOJ_MAX_SPEED="${STOW_SERVOJ_SPEED:-0.32}"
    export PRE_CAMERA_STREAM_DELAY_POLICY="${STOW_STREAM_DELAY_POLICY:-resync}"
    export STOW_FOREARM_FALLBACK_FRACTIONS="${STOW_FOREARM_FALLBACK_FRACTIONS:-0.60,0.50,0.40,0.30}"
    export MOTION_STREAM_DELAY_POLICY=resync
    exec bash "$PRUNING_ROOT_ABS/workflow.sh" stow
    ;;
  camera-start|camera-strat)
    cd "$CAMERA_SCHEDULE_ROOT"
    exec bash robot_ops.sh capture-start "$@"
    ;;
  greenhouse-six-plan)
    cd "$CAMERA_SCHEDULE_ROOT"
    exec bash robot_ops.sh greenhouse-six-plan "$@"
    ;;
  greenhouse-six-view|greenhouse-six-view_v2)
    cd "$CAMERA_SCHEDULE_ROOT"
    # The six-view greenhouse path intentionally keeps environment point-cloud
    # collision disabled.  RobotLib still performs its normal self-collision
    # and whole-body reachability checks, and the existing 256-candidate
    # synchronized servoJ executor remains in use.
    export PRE_CAMERA_USE_ENVIRONMENT=0
    export PRE_CAMERA_PLANNING_MODE="${PRE_CAMERA_PLANNING_MODE:-whole_body_cached}"
    export PRE_CAMERA_EXECUTION_MODE="${PRE_CAMERA_EXECUTION_MODE:-servoj}"
    export PRE_CAMERA_SERVOJ_BODY_MODE="${PRE_CAMERA_SERVOJ_BODY_MODE:-synchronized}"
    # The cached six-view routes already pass live FK/limits/collision checks;
    # use the faster continuous profile for the actual route execution.
    export PRE_CAMERA_SERVOJ_HZ="${PRE_CAMERA_SERVOJ_HZ:-100}"
    export PRE_CAMERA_SERVOJ_MAX_SPEED="${PRE_CAMERA_SERVOJ_MAX_SPEED:-0.26}"
    export PRE_CAMERA_JOINT_ACCELERATION="${PRE_CAMERA_JOINT_ACCELERATION:-0.36}"
    export MOTION_TRUNK_MAX_SPEED="${MOTION_TRUNK_MAX_SPEED:-0.15}"
    export PRE_CAMERA_IK_MAX_CANDIDATES="${PRE_CAMERA_IK_MAX_CANDIDATES:-256}"
    export PRE_CAMERA_IK_CANDIDATES="${PRE_CAMERA_IK_CANDIDATES:-8}"
    # Cache misses use the original cumulative expansion: 32 -> 64 -> 128
    # -> 256. Previously evaluated samples remain in the pool.
    export PRE_CAMERA_IK_SEARCH_CANDIDATES="${PRE_CAMERA_IK_SEARCH_CANDIDATES:-32}"
    export PRE_CAMERA_IK_ATTEMPTS="${PRE_CAMERA_IK_ATTEMPTS:-32}"
    export PRE_CAMERA_IK_CACHE_DIRECT="${PRE_CAMERA_IK_CACHE_DIRECT:-1}"
    pruning_refresh_robot_network || exit 1
    # Keep the last successful capture markers across controller/network
    # restarts.  A new six-view run replaces the marker only after a new
    # fused directory has actually been published.
    previous_fused=$(model_input_current fused)
    # Snapshot robot_ops.sh before a long six-view run.  Editing the shared
    # script while bash is parsing its case body can otherwise expose a
    # half-written file and produce a misleading syntax error at an unrelated
    # line (the single-command run then works again after the write finishes).
    robot_ops_snapshot=$(mktemp "$CAMERA_SCHEDULE_ROOT/.robot_ops_run.XXXXXX.sh")
    cp -- "$CAMERA_SCHEDULE_ROOT/robot_ops.sh" "$robot_ops_snapshot"
    if ! bash -n "$robot_ops_snapshot"; then
      rm -f "$robot_ops_snapshot"
      echo 'robot_ops.sh failed syntax validation before greenhouse capture.' >&2
      exit 2
    fi
    if "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" "$mode" -- \
         bash "$robot_ops_snapshot" "$mode" "$@"; then
      robot_ops_rc=0
    else
      robot_ops_rc=$?
    fi
    rm -f "$robot_ops_snapshot"
    if [ "$robot_ops_rc" -ne 0 ]; then
      exit "$robot_ops_rc"
    fi
    current_fused=$(model_input_current fused)
    if [ -z "$current_fused" ] || [ "$current_fused" = "$previous_fused" ]; then
      if [ "${PRUNING_REQUIRE_FRESH_SIX_VIEW:-0}" != 1 ] && [ -s "$PERSONAL_RUN_ROOT/latest_four_view.txt" ]; then
        echo "Six-view produced no new fused capture; reusing last successful capture: $(cat "$PERSONAL_RUN_ROOT/latest_four_view.txt")" >&2
        exit 0
      fi
      echo 'Six-view did not publish a fused capture and no previous capture is available.' >&2
      exit 1
    fi
    capture=$("$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/snapshot_capture.py" raw-coarse "$(model_input_source fused)")
    # coarse consumes the same fused-capture pointer for either 4 or 6 views.
    printf '%s\n' "$capture" > "$PERSONAL_RUN_ROOT/latest_four_view.txt"
    exit 0
    ;;
  dual-plan|dual-status|dual-next|dual-run|dual-auto-run|dual-run-avoidance|dual-auto-run-avoidance)
    if [[ "$mode" == dual-run || "$mode" == dual-auto-run ||
          "$mode" == dual-run-avoidance || "$mode" == dual-auto-run-avoidance ]]; then
      # Paired fine/grasp motion uses x86 RobotLib and the local servoJ
      # executor.  Permit a temporarily offline AGX to keep this round
      # moving; greenhouse-six-view still requires both roles online.
      export PRUNING_NETWORK_ALLOW_PARTIAL=1
      pruning_refresh_robot_network || exit 1
    fi
    if [[ "$mode" == dual-run-avoidance || "$mode" == dual-auto-run-avoidance ]]; then
      export DUAL_USE_ENVIRONMENT=1
      mode="${mode%-avoidance}"
      echo "Camera-only environment avoidance enabled; six-view and grasp motion remain unchanged." >&2
    fi
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/dual_workflow.py" "$mode" "$@"
    ;;
  dual-preflight)
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/dual_preflight.py" "$@"
    ;;
  move-camera|capture|fine|grasp|move-grasp|open|close)
    if [[ "${1:-}" == both ]]; then
      shift
      case "$mode" in
        move-camera|move-grasp|capture|open|close) pruning_refresh_robot_network || exit 1 ;;
      esac
      exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/dual_workflow.py" "$mode" "$@"
    fi
    ;;
esac
# Verify roles before any robot/data command, before invalidating run pointers.
case "$mode" in
  stow|four-view|capture|move-camera|move-grasp|open|close|clean-cloud|coarse|fine|network-check|greenhouse-six-view|greenhouse-six-view_v2)
    pruning_refresh_robot_network || exit 1
    ;;
esac
resolve_pruning_port() {
  if [ -n "${PRUNING_PORT:-}" ]; then
    printf '%s\n' "$PRUNING_PORT"
    return
  fi
  # A service started with `PRUNING_PORT=8766 bash workflow.sh service`
  # does not export that variable to a later shell. Reuse a resident service
  # automatically, while retaining 8765 as the normal default.
  if ss -ltn 2>/dev/null | awk '$4 ~ /(^|:)8765$/ { found=1 } END { exit(found ? 0 : 1) }'; then
    printf '8765\n'
  elif ss -ltn 2>/dev/null | awk '$4 ~ /(^|:)8766$/ { found=1 } END { exit(found ? 0 : 1) }'; then
    printf '8766\n'
  else
    printf '8765\n'
  fi
}

common=(--config-path "$PRUNING_CONFIG" --remote-cache-root "$PRUNING_ROOT/data/test"
  --max-predictions 12 --min-relative-score 0.001
  --peak-radius 14 --coarse-tiled-inference --coarse-tile-fraction 0.60
  --resolve-coarse-overlaps --coarse-overlap-dedup-iou 0.75 --coarse-overlap-target-iou 0.50
  --coarse-overlap-max-shift-fraction 0.25 --crop-fraction 0.35 --saved-size 384 --safe-margin 0.03
  --rescue-joint-confidence-threshold 0.20 --region-relative-threshold 0.03
  --pixel-color-jump-threshold 0.15 --no-use-3d-depth-for-2d-connectivity
  --second-peak-rescue --rescue-min-peak-distance-fraction 0.15
  --rescue-match-distance-fraction 0.10 --rescue-mask-relative-threshold 0.20
  --rescue-mask-dilation 30 --rescue-mask-fill median --green-filter
  --green-weight-floor 0.10 --green-mask-dilation 2 --region-score-quantile 0.75
  --boundary-filter --boundary-threshold 0.45 --boundary-closing-iterations 1
  --shape-refine --shape-turn-angle-deg 55.0 --min-weighted-region-pixels 60.0
  --region-connectivity-radius-m 0.008 --cylinder-min-radius-m 0.0025
  --cylinder-max-radius-m 0.010 --cylinder-radius-quantile 0.80
  --cylinder-confidence-power 2.0 --top-k 12 --region-workers 4 --detailed-output
  --no-render-diagnostics)
select_gpu() {
  local gpu="$1"
  if ! [[ "$gpu" =~ ^[0-9]+$ ]]; then
    echo "PRUNING_GPU must be a nonnegative physical GPU index, got: $gpu" >&2
    exit 2
  fi
}
select_grasp_gpus() {
  if [ "$(uname -m)" = aarch64 ]; then
    printf '0\n'
    return 0
  fi
  local minimum_mib="${GRASPGENX_MIN_FREE_MIB:-16000}"
  local selected
  selected=$(nvidia-smi --query-gpu=index,memory.free,utilization.gpu --format=csv,noheader,nounits 2>/dev/null \
    | awk -F',' -v minimum="$minimum_mib" '{gsub(/[[:space:]]/,"",$1); gsub(/[[:space:]]/,"",$2); gsub(/[[:space:]]/,"",$3); if ($2 >= minimum && $3 <= 30) print $1}' \
    | paste -sd, -)
  if [ -z "$selected" ]; then
    echo "No GPU has at least ${minimum_mib} MiB free for GraspGenX; set GRASPGENX_GPUS explicitly or free a GPU." >&2
    return 1
  fi
  printf '%s\n' "$selected"
}

case "$mode" in
  network-check)
    require_camera=0
    for arg in "$@"; do [[ "$arg" == "--require-camera" ]] && require_camera=1; done
    if ! /usr/sbin/ip -o -4 addr show 2>/dev/null | awk '{print $4}' | grep -q '^192\.168\.11\.2/'; then
      echo 'FAIL AGX wired address 192.168.11.2 is not configured' >&2
      exit 1
    fi
    echo 'PASS AGX wired address 192.168.11.2'
    host="${CORAL_X86_WIRED_HOST:-192.168.11.3}"
    check_tcp() { local port="$1"; timeout 3 bash -c "</dev/tcp/${host}/${port}" >/dev/null 2>&1; }
    check_tcp 22 && echo "PASS x86 ssh ${host}:22" || { echo "FAIL x86 ssh ${host}:22" >&2; exit 1; }
    check_tcp 50051 && echo "PASS RobotLib ${host}:50051" || { echo "FAIL RobotLib ${host}:50051" >&2; exit 1; }
    if [[ "$require_camera" == 1 ]]; then
      bash "$CAMERA_SCHEDULE_ROOT/robot_ops.sh" capture-start || exit 1
      check_tcp 8796 && echo "PASS camera http://${host}:8796/" || { echo "FAIL camera ${host}:8796" >&2; exit 1; }
    fi
    exit 0
    ;;
  check)
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/check_environment.py"
    ;;
  service)
    PRUNING_GPU="${PRUNING_GPU:-0}"
    select_gpu "$PRUNING_GPU"
    export CUDA_VISIBLE_DEVICES="$PRUNING_GPU"
    exec "$PYTHON_BIN" pretrain/three_view_pretrain_service.py \
      --config-path "$PRUNING_CONFIG" --host 127.0.0.1 --port "${PRUNING_PORT:-8765}" --debug -- \
      --coarse-view-batch-size 2 --region-workers 4 "$@"
    ;;
  coarse)
    pruning_coarse_profile_args
    echo "Coarse VLM profile: ${PRUNING_COARSE_PROFILE}; fine settings unchanged." >&2
    coarse_source="${PRUNING_COARSE_SOURCE:-}"
    previous_coarse_marker=""
    if [ -s "$PERSONAL_RUN_ROOT/latest_coarse.txt" ]; then
      previous_coarse_marker=$(cat "$PERSONAL_RUN_ROOT/latest_coarse.txt")
    fi
    if [ -z "$coarse_source" ]; then
      if [ ! -s "$PERSONAL_RUN_ROOT/latest_four_view.txt" ]; then
        # Keep the last published six-view capture across robot/controller and
        # laptop network restarts.  The marker is recreated from the newest
        # local raw-coarse snapshot when an interrupted shell lost it.
        coarse_source=$(find "$PERSONAL_RUN_ROOT/../../captures/$(hostname)" \
          -path '*/raw-coarse/*/fused' -type d -printf '%T@ %p\n' 2>/dev/null \
          | sort -nr | head -1 | cut -d' ' -f2-)
        if [ -n "$coarse_source" ]; then
          printf '%s\n' "$coarse_source" > "$PERSONAL_RUN_ROOT/latest_four_view.txt"
          echo "Reusing latest published six-view capture: $coarse_source" >&2
        else
          echo 'No successful six-view capture is available.' >&2
          exit 1
        fi
      else
        coarse_source=$(cat "$PERSONAL_RUN_ROOT/latest_four_view.txt")
      fi
    fi
    capture=$("$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/snapshot_capture.py" coarse "$coarse_source")
    "$PYTHON_BIN" pretrain/three_view_pretrain_client.py \
      --server "http://127.0.0.1:$(resolve_pruning_port)/infer" \
      "$capture" \
      --stage coarse "${common[@]}" "${PRUNING_COARSE_ARGS[@]}" \
      --robot-urdf "$WHOLE_BODY_URDF_PATH" \
      --kinematic-results-dir "$CALIBRATION_CONFIG_ROOT/kinematic_results" \
      --active-max-views 12 --backup-candidates-per-region 10 \
      --min-cluster-continuity 0.80 --min-cluster-points 30 \
      --camera-distances 0.13 0.14 0.15 --camera-arm-side-policy inward --flange-output-path "$CAMERA_CANDIDATES_PATH" "$@"
    cp "$CAMERA_CANDIDATES_PATH" "$capture/three_view_pretrain_3d/camera_wrist_roll_flange_candidates.json"
    if [ -s "$capture/three_view_pretrain_3d/secondary_view_plan.json" ]; then
      printf '%s\n' "$capture" > "$PERSONAL_RUN_ROOT/latest_coarse.txt"
    elif [ "${PRUNING_REQUIRE_FRESH_SIX_VIEW:-0}" = 1 ]; then
      echo "Current plant coarse produced no camera targets: $capture; not reusing a previous plant's coarse plan or dual queue." >&2
      exit 1
    elif [ -n "$previous_coarse_marker" ] && [ -s "$previous_coarse_marker/three_view_pretrain_3d/secondary_view_plan.json" ]; then
      printf '%s\n' "$previous_coarse_marker" > "$PERSONAL_RUN_ROOT/latest_coarse.txt"
      echo "Coarse produced no targets; preserving previous valid coarse/dual queue: $previous_coarse_marker" >&2
    else
      echo "Coarse produced no targets and no previous valid coarse plan exists: $capture" >&2
      exit 1
    fi
    "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/plant_session.py" preview "$capture"
    ;;
  grasp-preview)
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/grasp_preview.py" "$@"
    ;;
  fine|grasp)
    side="${1:-right}"
    case "$side" in left|right) ;; *) echo 'side must be left or right' >&2; exit 2;; esac
    if [ "$#" -gt 0 ]; then shift; fi
    if [ "$mode" = fine ]; then
      fine_source="${PRUNING_FINE_SOURCE:-}"
      if [ -z "$fine_source" ]; then
        if [ ! -s "$PERSONAL_RUN_ROOT/latest_capture_${side}.txt" ]; then
          echo "No successful capture $side selected; run capture $side first. Refusing old remote input." >&2
          exit 1
        fi
        fine_source=$(cat "$PERSONAL_RUN_ROOT/latest_capture_${side}.txt")
      fi
      capture=$("$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/fine_capture.py" prepare "$side" \
        "$fine_source")
      "$PYTHON_BIN" pretrain/three_view_pretrain_client.py \
        --server "http://127.0.0.1:$(resolve_pruning_port)/infer" \
        "$capture" \
        --stage fine "${common[@]}" --inference-batch-size 2 \
        --min-candidate-score 0.28 --region-relative-threshold 0.03 "$@"
      "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/fine_capture.py" complete "$side" "$capture"
      exit 0
    fi
    grasp_input="${PRUNING_GRASP_INPUT:-}"
    if [ -z "$grasp_input" ]; then
      grasp_input=$("$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/fine_capture.py" input "$side")
    fi
    # Respect an explicit GPU list. Otherwise select only cards with enough
    # currently free memory; busy training/service cards are not auto-used.
    if [ "$(uname -m)" = aarch64 ]; then
      export CUDA_VISIBLE_DEVICES=0
      export GRASPGENX_MULTI_GPU=0
    else
      export CUDA_VISIBLE_DEVICES="${GRASPGENX_GPUS:-$(select_grasp_gpus)}"
      export GRASPGENX_MULTI_GPU=1
    fi
    echo "GraspGenX CUDA_VISIBLE_DEVICES=$CUDA_VISIBLE_DEVICES" >&2
    # AGX timing on the same captured branch: larger diffusion batches avoid
    # repeating the object/gripper encoders for hundreds of tiny batches.
    # Chunk size changes execution only; the sample count is set below.
    export GRASPGENX_SAMPLE_CHUNK="${GRASPGENX_SAMPLE_CHUNK:-32768}"
    # Finish the inference process so archive_grasp can publish its result.
    # Set to 0 explicitly to keep the interactive viewer / Enter prompt.
    export GRASPGENX_NONINTERACTIVE="${GRASPGENX_NONINTERACTIVE:-1}"
    export GRASPGENX_COLLISION_BATCH_SIZE="${GRASPGENX_COLLISION_BATCH_SIZE:-16}"
    export GRASPGENX_COLLISION_SCENE_CHUNK="${GRASPGENX_COLLISION_SCENE_CHUNK:-4096}"
    export GRASPGENX_COLLISION_ENGINE="${GRASPGENX_COLLISION_ENGINE:-ckdtree}"
    cd "$GRASPGENX_ROOT"
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/archive_grasp.py" \
      --input "$grasp_input" --publish "$GRIPPER_CANDIDATES_PATH" --state "$PERSONAL_RUN_ROOT/latest_grasp_${side}.json" -- \
      "$PYTHON_BIN" scripts/demo_scene_pc.py \
      --checkpoints "$GRASPGENX_CHECKPOINT_DIR" \
      --sample_data_dir "$grasp_input" \
      --scene 01 --gripper_name 'gripper_w_v2_description - coral' \
      --return_topk --topk_num_grasps 5000 --grasp_threshold 0.01 \
      --min_obj_points "${GRASPGENX_MIN_OBJ_POINTS:-21}" --num_grasps "${GRASPGENX_NUM_GRASPS:-10000}" --moe_obb_face_mode cutting-only \
      --flange_candidates_per_object "${GRASPGENX_FLANGE_CANDIDATES_PER_OBJECT:-10}" \
      --grasp_y_axis_base_z_max_angle_deg 180 --moe_camera_facing_weight 0.3 \
      --collision_threshold 0.000001 --collision_z_min 0.06 --num_collision_samples 4000 \
      --max_scene_points "${GRASPGENX_MAX_SCENE_POINTS:-50000}" --collision_second_state urdf-limits --no-collision_final_check \
      --collision_target_axis_scale 1 --plot_top_mesh \
      --collision-cleanup-radius-mm 0.6 --collision-cleanup-min-neighbors 10 \
      --tcp_profiles "$GRASPGENX_ROOT/assets/tcp/tcp_profiles.json" --target_arm "$side" --inward_approach \
      --grasp_preview_output "$PERSONAL_RUN_ROOT/grasp_${side}.html" \
      --flange_candidates_output "$GRIPPER_CANDIDATES_PATH" "$@"
    ;;
  collect-ablation)
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/collect_ablation.py" "$@"
    ;;
  new-plant)
    "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/plant_session.py" new "${1:-plant}"
    ;;
  init)
    "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/setup_robot_ssh.py"
    "$PYTHON_BIN" -c 'import torch; print("torch",torch.__version__,"CUDA",torch.version.cuda,"visible GPUs",torch.cuda.device_count())'
    echo "Personal repositories: $PRUNING_ROOT $GRASPGENX_ROOT $CAMERA_SCHEDULE_ROOT"
    ;;
  preview)
    test -s "$PERSONAL_RUN_ROOT/latest_coarse.txt"
    exec "$PYTHON_BIN" -m http.server 8082 --bind 127.0.0.1 --directory "$PERSONAL_RUN_ROOT/preview"
    ;;
  clean-cloud)
    test -s "$PERSONAL_RUN_ROOT/latest_coarse.txt"
    capture=$(cat "$PERSONAL_RUN_ROOT/latest_coarse.txt")
    cleanup_dir=$(mktemp -d "$PERSONAL_RUN_ROOT/cleanup.XXXXXXXX")
    cd "$GRASPGENX_ROOT"
    "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" clean-cloud -- "$PYTHON_BIN" scripts/ee_pose/visualize_collision_cloud_cleanup.py \
      "$capture" --collision-cleanup-radius-mm 3.0 --collision-cleanup-min-neighbors 28 \
      --save-cleaned "$cleanup_dir/cloud_cleaned.ply" --save-removed "$cleanup_dir/cloud_removed.ply" \
      --no-view
    printf '%s\n' "$capture" > "$cleanup_dir/source_capture.txt"
    printf '%s\n' "${PLANT_RUN:-}" > "$cleanup_dir/plant_run.txt"
    printf '%s\n' "$cleanup_dir" > "$PERSONAL_RUN_ROOT/latest_cleanup.txt"
    ;;
  stow|four-view|capture)
    side="${1:-right}"
    case "$side" in right|left) ;; *) exit 2;; esac
    cd "$CAMERA_SCHEDULE_ROOT"
    if [ "$mode" = stow ]; then
      # Direct `workflow.sh stow` is also used during calibration.  Keep the
      # same tolerant X86 stream as automatic travel-stow.
      export PRE_CAMERA_SERVOJ_HZ="${STOW_SERVOJ_HZ:-100}"
      export PRE_CAMERA_SERVOJ_MAX_SPEED="${STOW_SERVOJ_SPEED:-0.32}"
      export PRE_CAMERA_STREAM_DELAY_POLICY="${STOW_STREAM_DELAY_POLICY:-resync}"
      export STOW_FOREARM_FALLBACK_FRACTIONS="${STOW_FOREARM_FALLBACK_FRACTIONS:-0.60,0.50,0.40,0.30}"
      export MOTION_STREAM_DELAY_POLICY=resync
      exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" stow -- "$PYTHON_BIN" return_fixed_stow_remote.py --confirm RETURN_FIXED_NAVIGATION_STOW
    elif [ "$mode" = four-view ]; then
      previous_fused=$(model_input_current fused)
      : "${PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG:=37.5}"
      : "${PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG:=95.0}"
      # Plant point-cloud collision is opt-in while its RobotLib envelope is
      # being calibrated; stale/overgrown clouds must not make valid camera
      # targets appear unreachable.
      : "${PRE_CAMERA_USE_ENVIRONMENT:=0}"
      export PRE_CAMERA_PLANNING_MODE=trunk_candidates
      : "${PRE_CAMERA_EXECUTION_MODE:=servoj}"
      : "${PRE_CAMERA_SERVOJ_BODY_MODE:=synchronized}"
      : "${PRE_CAMERA_SERVOJ_HZ:=100}"
      export LAB_FOUR_VIEW_SESSION="${1:-}"
      if [[ -z "$LAB_FOUR_VIEW_SESSION" && -f multi_plant_runs/LATEST/session.json ]]; then
        LAB_FOUR_VIEW_SESSION=$(readlink -e multi_plant_runs/LATEST)
      fi
      if [[ -n "$LAB_FOUR_VIEW_SESSION" ]]; then
        "$PYTHON_BIN" -c '
import json, sys
from pathlib import Path
state = json.loads((Path(sys.argv[1]) / "session.json").read_text())
if state.get("state") != "base_arrived_requires_close_relocalization":
    sys.exit("先完成本株 lab-small-plant-approach 的到位复核，再运行 four-view。")
' "$LAB_FOUR_VIEW_SESSION"
      fi
      export LAB_FOUR_VIEW_TRUNK_EXPANSION=1
      export MOTION_TRUNK_EXPANDED_MAX_CANDIDATES="${LAB_FOUR_VIEW_MAX_TRUNK_CANDIDATES:-104}"
      : "${PRE_CAMERA_SERVOJ_MAX_SPEED:=0.20}"
      : "${PRE_CAMERA_JOINT_SPEED:=0.20}"
      export PRE_CAMERA_EXECUTION_MODE PRE_CAMERA_SERVOJ_BODY_MODE PRE_CAMERA_SERVOJ_HZ PRE_CAMERA_SERVOJ_MAX_SPEED PRE_CAMERA_JOINT_SPEED
      export PRE_CAMERA_WBC_MODE=off
      export PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG
      export PRE_CAMERA_USE_ENVIRONMENT PRE_CAMERA_PLANNING_MODE
      : "${POINTCLOUD_DEBUG:=1}"
      export POINTCLOUD_DEBUG
      "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" four-view -- bash robot_ops.sh four-view-autonomous MOVE_DUAL_ARM_4_VIEWS_2MM
      current_fused=$(model_input_current fused)
      if [ -z "$current_fused" ] || [ "$current_fused" = "$previous_fused" ]; then
        echo 'Four-view did not publish a new fused capture; refusing historical input.' >&2
        exit 1
      fi
      capture=$("$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/snapshot_capture.py" raw-coarse "$(model_input_source fused)")
      printf '%s\n' "$capture" > "$PERSONAL_RUN_ROOT/latest_four_view.txt"
    else
      rm -f "$PERSONAL_RUN_ROOT/latest_successful_fine_${side}.json" "$PERSONAL_RUN_ROOT/latest_capture_${side}.txt"
      "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" "capture_$side" -- "$PYTHON_BIN" single_camera/single_camera_capture.py "$side" --mode plant-clean
      capture=$("$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/snapshot_capture.py" "raw-fine_$side" "$(model_input_source "${side}_single")")
      printf '%s\n' "$capture" > "$PERSONAL_RUN_ROOT/latest_capture_${side}.txt"
    fi
    ;;
  move-camera|move-grasp|open|close)
    side="${1:-right}"
    case "$side" in right|left) ;; *) exit 2;; esac
    cd "$GRASPGENX_ROOT"
    if [ "$mode" = open ]; then
      # The scissors must pass the branch nearly closed.  `open` means the
      # controller's full 1.0 range and is unsafe for this approach; use the
      # calibrated small opening instead.
      exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" "$mode" -- "$PYTHON_BIN" scripts/ee_pose/gripper.py "$side" middle 0.009
    elif [ "$mode" = close ]; then
      exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" "$mode" -- "$PYTHON_BIN" scripts/ee_pose/gripper.py "$side" close
    fi
    if [ "$mode" = move-camera ]; then
      test -s "$PERSONAL_RUN_ROOT/latest_coarse.txt"; kind=camera
    else
      "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/validate_grasp_selection.py" "$side"
      kind=grasp
    fi
    echo "Robot motion: first successful plan moves immediately."
    # Keep whole-body numerical IK, but execute its checked route through the
    # high-frequency servoJ sender.  Explicit MOTION_EXECUTION_MODE=wait or
    # stream remains available for a controlled compatibility comparison.
    : "${MOTION_EXECUTION_MODE:=servoj}"
    : "${MOTION_PLANNING_MODE:=whole_body}"
    if [ "$kind" = camera ]; then
      : "${JOINT_SPEED:=${MOTION_CAMERA_SPEED:-0.26}}"
    else
      : "${JOINT_SPEED:=${MOTION_GRASP_TRANSFER_SPEED:-0.26}}"
    fi
    : "${JOINT_ACCELERATION:=0.36}"
    : "${MOTION_TRUNK_MAX_SPEED:=0.15}"
    # Keep the final cutting approach checked and continuous, but remove the
    # old 0.075 rad/s cap that made the last cached phase disproportionately
    # slow. The explicit env override remains available for delicate tests.
    : "${MOTION_FINAL_APPROACH_SPEED:=0.12}"
    : "${MOTION_HZ:=100}"
    export MOTION_EXECUTION_MODE MOTION_PLANNING_MODE JOINT_SPEED JOINT_ACCELERATION MOTION_HZ MOTION_TRUNK_MAX_SPEED MOTION_FINAL_APPROACH_SPEED
    : "${WHOLE_BODY_IK_MAX_CANDIDATES:=256}"
    export WHOLE_BODY_IK_MAX_CANDIDATES
    # Environment point-cloud collision is disabled for the current greenhouse
    # phase. Re-enable explicitly with PRUNING_USE_ENVIRONMENT=1 after cloud
    # calibration is revisited; grasp motion always remains no-environment.
    environment_args=(--no-environment)
    : "${PRUNING_USE_ENVIRONMENT:=0}"
    if [ "$mode" = move-camera ] && [ "$PRUNING_USE_ENVIRONMENT" = 1 ]; then
      camera_environment_cloud=/home/corenetic/pruning_data/model_inputs/fused/fused/cloud_cleaned.ply
      if ! ssh -o BatchMode=yes -o ConnectTimeout=8 coral-x86 \
          "test -r '$camera_environment_cloud'"; then
        echo "Cleaned collision cloud unavailable; run bash workflow.sh clean-cloud before move-camera." >&2
        exit 1
      fi
      environment_args=(--environment --environment-point-cloud "$camera_environment_cloud")
    fi
    ENV_COLLISION_DISTANCE="${ENV_COLLISION_DISTANCE:-0.0000001}" \
    exec "$PYTHON_BIN" "$PRUNING_ROOT_ABS/local/g38/log_step.py" "$mode" -- "$PYTHON_BIN" scripts/ee_pose/move_to_grasp_sampled_rrt.py \
      --whole-body "${environment_args[@]}" \
      --planner rrtconnect --planning-time 5 --verbose --runtime-collision-check \
      --interactive SCHEDULE "$kind" "$side"
    ;;
  *)
    echo 'Usage: bash workflow.sh auto-plant [--six-view-v2] [--plants N --move-between-plants]|auto-plant-avoidance [--six-view-v2] [--plants N --move-between-plants]|auto-plant-row-right --plants N|auto-plant-row-left --plants N|fixed-next-plant TOKEN|fixed-turn ACTION TOKEN|row-transition ACTION TOKEN|network-check [--require-camera]|new-plant LABEL|init|check|service|coarse|fine SIDE|grasp SIDE|grasp-preview SIDE [--port PORT]|preview|clean-cloud|stow|four-view|greenhouse-six-plan|greenhouse-six-view|greenhouse-six-view_v2|capture SIDE|move-camera SIDE|move-grasp SIDE|open SIDE|close SIDE|dual-plan|dual-preflight|dual-status|dual-run|dual-run-avoidance|dual-auto-run|dual-auto-run-avoidance|dual-next [--skip-round|--manual-cut]'
    echo 'Lab: lab-small-plant [--plants 1|2] [--coarse-original|--coarse-fast] | lab-small-plant-discover SCAN_HEAD_FOR_MULTI_PLANT | lab-small-plant-approach LATEST MOVE_BASE_TO_SELECTED_PLANT'
    echo 'SIDE: left|right|both; both processes assigned left/right branches as one pair. Motion also accepts --plan-only.'
    echo 'Coarse and all auto-plant commands: --coarse-fast for accelerated coarse; --coarse-original for original parameters (default). Fine is unchanged by this switch.'
    echo 'Select physical GPUs with PRUNING_GPU and GRASPGENX_GPUS; each must have free memory.'
    ;;
esac
