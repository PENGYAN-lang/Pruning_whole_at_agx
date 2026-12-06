#!/bin/bash
set -euo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PYTHON_BIN="${PYTHON_BIN:-}"
UNIFIED_PYTHON="${AGX_OFFLINE_ROOT:-/mnt/nova_ssd/offline_pruning_from_g32}/venv/bin/python"
if [[ -z "$PYTHON_BIN" && -x "$UNIFIED_PYTHON" ]]; then
  PYTHON_BIN="$UNIFIED_PYTHON"
fi
if [[ -z "$PYTHON_BIN" && -x "$HERE/camera/bin/python" ]]; then
  PYTHON_BIN="$HERE/camera/bin/python"
fi
if [[ -z "$PYTHON_BIN" ]]; then
  PYTHON_BIN=$(command -v python3 || true)
fi
if [[ -z "$PYTHON_BIN" || ! -x "$PYTHON_BIN" ]]; then
  PYTHON_BIN=/usr/bin/python3
fi
export PYTHONNOUSERSITE="${PYTHONNOUSERSITE:-1}"
export WHOLE_BODY_IK_WORKERS="${WHOLE_BODY_IK_WORKERS:-8}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
ROBOT=("$PYTHON_BIN" "$HERE/robot.py" --)
RUNTIME=/home/corenetic/pruning_runtime
NATIVE_CAPTURE_STARTED=0
PARALLEL_CAPTURE_STARTED=0
FOUR_VIEW_TRANSPORT=${FOUR_VIEW_TRANSPORT:-direct}
head_alloc_conf=expandable_segments:True
if [[ "${PRUNING_CAPTURE_LOCAL:-0}" == 1 ]]; then head_alloc_conf=expandable_segments:False; fi
FOUR_VIEW_AUTONOMOUS_TRANSPORT=${FOUR_VIEW_AUTONOMOUS_TRANSPORT:-direct}
CORAL_X86_WIRED_HOST=${CORAL_X86_WIRED_HOST:-192.168.11.3}
CORAL_X86_ROUTE_READY=0

ensure_coral_password() {
  if [[ -n "${CORAL_X86_PASSWORD:-}" ]]; then
    return
  fi
  # robot.py/robot_ftp.py can authenticate with the configured local SSH key.
  # Do not prompt for a password when key authentication is available.
  local key_path="${CORAL_X86_SSH_KEY:-}"
  if [[ -z "$key_path" ]]; then
    for key_path in "$HOME/.ssh/id_ed25519" "$HOME/.ssh/id_ed25519_a100"; do
      [[ -f "$key_path" ]] && return
    done
  elif [[ -f "$key_path" ]]; then
    return
  fi
  if [[ ! -t 0 ]]; then
    echo "CORAL_X86_PASSWORD 未设置且当前没有交互终端；请先 export CORAL_X86_PASSWORD" >&2
    exit 2
  fi
  local entered_password
  if ! read -r -s -p "coral-x86 corenetic 密码: " entered_password; then
    echo >&2
    echo "未读取到 coral-x86 密码" >&2
    exit 2
  fi
  echo
  if [[ -z "$entered_password" ]]; then
    echo "coral-x86 密码不能为空" >&2
    exit 2
  fi
  export CORAL_X86_PASSWORD="$entered_password"
}

run_robot() {
  ensure_x86_route
  ensure_coral_password
  "${ROBOT[@]}" "$@"
}

running_on_agx() {
  [[ -n "${AGX_OFFLINE_ROOT:-}" ]] && return 0
  /usr/sbin/ip -o -4 addr show 2>/dev/null | awk '{print $4}' | \
    grep -Eq '^192\.168\.11\.2/'
}

ensure_x86_route() {
  export FOUR_VIEW_TRANSPORT=direct
  if [[ "$CORAL_X86_ROUTE_READY" == 1 ]]; then
    return 0
  fi
  if ! running_on_agx; then
    echo "此流程要求在 AGX 上运行；只使用 AGX 192.168.11.2 -> X86 ${CORAL_X86_WIRED_HOST} 有线链路。" >&2
    return 1
  fi
  export CORAL_X86_SSH_HOST="$CORAL_X86_WIRED_HOST"
  export CORAL_X86_SSH_PORT=22
  export ROBOT_ENDPOINT="$CORAL_X86_WIRED_HOST:50051"
  export AIM_URL="http://$CORAL_X86_WIRED_HOST:8796"
  if ! "$PYTHON_BIN" "$HERE/robot.py" -- hostname >/dev/null 2>&1; then
    echo "AGX 192.168.11.2 -> X86 有线 SSH 不可用：$CORAL_X86_WIRED_HOST:22。" >&2
    return 1
  fi
  CORAL_X86_ROUTE_READY=1
  echo "使用 AGX -> X86 内部有线 $CORAL_X86_WIRED_HOST" >&2
}

wait_for_camera_service() {
  local url="${AIM_URL:?AIM_URL is not configured}"
  local attempt
  for attempt in $(seq 1 60); do
    if command -v curl >/dev/null 2>&1; then
      if curl -fsS --connect-timeout 1 --max-time 2 \
          "${url%/}/" -o /dev/null >/dev/null 2>&1; then
        echo "相机 HTTP 已就绪：$url" >&2
        return 0
      fi
    elif AIM_URL="$url" "$PYTHON_BIN" -c \
        'import os, urllib.request; r=urllib.request.urlopen(os.environ["AIM_URL"].rstrip("/") + "/", timeout=2); r.close()' \
        >/dev/null 2>&1; then
      echo "相机 HTTP 已就绪：$url" >&2
      return 0
    fi
    sleep 1
  done
  echo "相机 HTTP 服务 60 秒内未就绪：$url" >&2
  echo "请检查 X86 的 native_manual_ctl.sh、8796 端口和相机服务日志。" >&2
  return 1
}

show_camera_health() {
  local url="${AIM_URL:?AIM_URL is not configured}"
  if ! command -v curl >/dev/null 2>&1; then
    return 0
  fi
  echo "camera HTTP status (${url%/}/status):" >&2
  curl -fsS --connect-timeout 2 --max-time 5 \
    "${url%/}/status" >&2 || echo "<status unavailable>" >&2
  echo >&2
  echo "camera service log (${url%/}/log):" >&2
  curl -fsS --connect-timeout 2 --max-time 5 \
    "${url%/}/log" >&2 || echo "<log unavailable>" >&2
  echo >&2
}

wait_for_hand_rgb() {
  local url="${AIM_URL:?AIM_URL is not configured}"
  local attempt body
  for attempt in $(seq 1 40); do
    body=$(curl -fsS --connect-timeout 2 --max-time 5 \
      "${url%/}/status" 2>/dev/null || true)
    if CAMERA_STATUS_JSON="$body" "$PYTHON_BIN" - <<'PY' 2>/dev/null
import json, math, os, sys
try:
    state = json.loads(os.environ.get("CAMERA_STATUS_JSON", "{}"))
    ages = [float(state[f"{cam}_color"]) for cam in ("left", "right")]
    if all(math.isfinite(age) and age <= 3.0 for age in ages):
        raise SystemExit(0)
except (KeyError, TypeError, ValueError):
    pass
raise SystemExit(1)
PY
    then
      echo "左右 RGB 数据流已就绪" >&2
      return 0
    fi
    sleep 1
  done
  echo "左右 RGB 数据流未同时就绪；不会继续四视角流程。" >&2
  show_camera_health
  return 1
}

start_native_capture_service() {
  # Reuse the production camera service and its calibrated camera streams.
  # Upgrades/restarts are explicit; normal workflow startup is idempotent.
  if curl --noproxy '*' -fsS --max-time 4 "${AIM_URL:-http://${CORAL_X86_WIRED_HOST}:8796}/status" >/dev/null 2>&1; then
    echo "相机服务已运行，保留现有服务：${AIM_URL:-http://${CORAL_X86_WIRED_HOST}:8796}/" >&2
    return 0
  fi
  # Keep the X86 service's hand-camera recovery code in lockstep with this
  # checkout.  Upload happens before the service starts, so Python imports the
  # new module rather than retaining a stale already-imported copy.
  local runtime_link="$HERE/runtime_parallel/robot_manual_link_native.py"
  local service_link="$HERE/runtime_parallel/aim_manual_three_native.py"
  local transport_link="$HERE/runtime_parallel/robot_fast_link.py"
  [[ -f "$runtime_link" && -f "$service_link" && -f "$transport_link" ]] || {
    echo "missing native camera runtime module under $HERE/runtime_parallel" >&2
    return 2
  }
  ensure_coral_password
  "$PYTHON_BIN" "$HERE/robot_ftp.py" put \
    "$runtime_link" "$RUNTIME/robot_manual_link_native.py" \
    put "$service_link" "$RUNTIME/aim_manual_three_native.py" \
    put "$transport_link" "$RUNTIME/robot_fast_link.py"
  run_robot "$RUNTIME/native_manual_ctl.sh start"
  NATIVE_CAPTURE_STARTED=1
}

stop_native_capture_service() {
  # native_manual_ctl owns only the 8796 page and its native FFS sidecars.
  # Leave the RGB camera drivers and unrelated AGX services resident.
  if [[ "$NATIVE_CAPTURE_STARTED" != 1 ]]; then
    return 0
  fi
  run_robot "$RUNTIME/native_manual_ctl.sh stop" || {
    echo "warning: native capture service cleanup failed; inspect X86 native_manual_ctl status" >&2
    return 0
  }
  NATIVE_CAPTURE_STARTED=0
}

start_parallel_capture_service() {
  [[ "${POINTCLOUD_CAPTURE_PARALLEL:-0}" == 1 ]] || return 0
  local pair_link="$HERE/runtime_parallel/aim_native_pair.py"
  [[ -f "$pair_link" ]] || { echo "missing parallel capture service: $pair_link" >&2; return 2; }
  ensure_coral_password
  # Keep 8796 as the stable service; the experimental pair page owns only
  # 8797 and is used by autonomous_four_view.py when explicitly enabled.
  run_robot "pkill -f '[a]im_native_pair.py' 2>/dev/null || true"
  "$PYTHON_BIN" "$HERE/robot_ftp.py" put "$pair_link" "$RUNTIME/aim_native_pair.py"
  run_robot "nohup /usr/bin/python3 $RUNTIME/aim_native_pair.py --serve --host 0.0.0.0 --port 8797 --skip-preflight >/tmp/aim_native_pair.log 2>&1 </dev/null &"
  PARALLEL_CAPTURE_STARTED=1
  if [[ "${AIM_URL:-}" == *:8796 ]]; then
    export AIM_URL="${AIM_URL%:8796}:8797"
  else
    # The AGX-hop tunnel forwards only the production 8796 page.  Do not
    # claim pair mode there; autonomous_four_view will use the stable serial
    # endpoint instead of failing halfway through the run.
    echo "当前是 AGX->X86 隧道，未转发 8797；并行拍摄回退串行。" >&2
    export POINTCLOUD_CAPTURE_PARALLEL=0
  fi
  echo "已启用 X86 /shoot-pair 并行服务：$AIM_URL" >&2
}

stop_parallel_capture_service() {
  [[ "$PARALLEL_CAPTURE_STARTED" == 1 ]] || return 0
  run_robot "pkill -f '[a]im_native_pair.py' 2>/dev/null || true" || true
  PARALLEL_CAPTURE_STARTED=0
}

usage() {
  cat <<'EOF'
usage: bash robot_ops.sh COMMAND [ARGS]

Read-only:
  status                         collision / protection / error snapshot
  trunk                         read current knee, hip and waist angles
  chassis-status                read chassis parking-brake state
  preview KNEE HIP YAW          limits + monte02 URDF COM path check only

Motion (explicit):
  recover                        clear an E-stop self-margin lock safely
  recover-zero                   recover lock, then return trunk to 0 0 0
  recover-hard                   restart controller, then clear collision lock
  recover-hard-zero              restart controller, clear lock, then trunk 0 0 0
  zero                           upright trunk: 0 0 0
  bend KNEE HIP YAW             move trunk after brake + COM path check
  teach-left                     sensorless left-arm mode 2; no joint target
  teach-right                    right-arm mode 2 with scissors load
  chassis-release               release brake for manual chassis pushing
  chassis-engage                engage chassis parking brake again

Native three-view manual capture:
  capture-start                  start x86 page on port 8796
  capture-status                 page process status
  capture-stop                   stop page

Open the page at http://192.168.11.3:8796/ after capture-start.

Staged dual-arm four-view (head locate, then two manually captured pairs):
  four-view-plan HEAD_TOKEN       finite head framing + YOLO/MobileSAM + four flange targets
                                  HEAD_TOKEN must be FRAME_HEAD_FOR_PLANT
                                  no arm IK/path planning or dual-arm motion
  four-view-autonomous TOKEN      head locate, move both arms, capture 4 views, fuse
                                  TOKEN must be MOVE_DUAL_ARM_4_VIEWS_2MM
                                  inference uses camera Python; motion uses PRE_CAMERA_PYTHON
  four-view-replan SESSION        reuse completed head localisation; export flange targets only
  four-view-one PLAN VIEW TOKEN   move one view, verify camera, then stop
  four-view-pair PLAN N TOKEN    move only pair N (1 or 2), then stop; no capture/fuse
                                  TOKEN must be MOVE_DUAL_ARM_4_VIEWS_2MM
  four-view-stage PLAN TOKEN      pair 1; wait for Enter; pair 2; no capture/fuse
                                  PLAN may be LATEST (recommended; no timestamp copy)
  greenhouse-six-plan             export fixed six-view greenhouse targets
  greenhouse-six-view             move/capture/fuse six views; writes run on AGX SSD
  greenhouse-six-view_v2          shorter-plant six-view profile; writes a separate AGX SSD run

Timing debug (excludes arm planning/execution):
  POINTCLOUD_DEBUG=1 bash robot_ops.sh four-view-autonomous MOVE_DUAL_ARM_4_VIEWS_2MM
                                  prints timings and writes timing_*.json
  POINTCLOUD_CAPTURE_PARALLEL=0 POINTCLOUD_DEBUG=1 bash robot_ops.sh four-view-autonomous MOVE_DUAL_ARM_4_VIEWS_2MM
                                  fallback to serial camera requests

Multi-plant chassis approach:
  multi-plant-row ARGS             OFFLINE table-row prototype; --help for simulation/registry commands
  multi-plant-status               read navigation/map/chassis state; no motion
  fixed-next-plant TOKEN           route 90 deg (86.1 deg compensated target), drive 0.475 m, restore heading
  row-transition ACTION TOKEN     route 180 deg (176.9 deg compensated target) or 0.475 m row transfer
  fixed-turn ACTION TOKEN         standalone in-place turn test (90=86.0 deg; 180=176.9 deg)
  multi-plant-stow-register TOKEN  save visibly reviewed current arm travel posture
  multi-plant-stow-plan            collision-plan both arms back to saved posture
  multi-plant-stow-move TOKEN      execute latest reviewed stow plan
  multi-plant-nav-start TOKEN      legacy map-navigation start (not used by visual approach)
  multi-plant-discover TOKEN       mapless head scan + far FFS; base/arms stay still
  multi-plant-approach PLAN TOKEN  two visual/odom base steps, then fresh four-view PLAN
                                   PLAN may be LATEST
  multi-plant-done PLAN TOKEN      mark plant processed before discovering the next one
EOF
}

number() {
  [[ ${1:-} =~ ^[-+]?[0-9]+([.][0-9]+)?$ ]]
}

require_triple() {
  if [[ $# -ne 3 ]] || ! number "$1" || ! number "$2" || ! number "$3"; then
    echo "expected numeric KNEE HIP YAW in degrees" >&2
    exit 2
  fi
}

cmd=${1:-help}
shift || true
case "$cmd" in
  multi-plant-row)
    "$PYTHON_BIN" "$HERE/multi_plant_mission.py" row "$@"
    ;;
  status)
    run_robot "$RUNTIME/verify_clear_state_remote.py"
    ;;
  trunk)
    run_robot "$RUNTIME/tgoto.py"
    ;;
  chassis-status)
    run_robot "/usr/bin/python3 $RUNTIME/chassis_brake_remote.py status"
    ;;
  preview)
    require_triple "$@"
    run_robot "$RUNTIME/tgoto.py $1 $2 $3"
    ;;
  recover)
    run_robot "/usr/bin/python3 $RUNTIME/recover_collision_after_estop_remote.py --go --confirm RECOVER_MINIMAL_COLLISION_ESCAPE"
    ;;
  recover-zero)
    run_robot "/usr/bin/python3 $RUNTIME/recover_collision_after_estop_remote.py --go --confirm RECOVER_MINIMAL_COLLISION_ESCAPE"
    run_robot "/usr/bin/python3 $RUNTIME/trunk_servoj_remote.py --go --brake 0 0 0"
    ;;
  recover-hard|recover-hard-zero)
    run_robot --sudo systemctl restart rt_control.service
    run_robot "for i in \$(seq 1 30); do ss -lnt | grep -q ':50051 ' && exit 0; sleep 1; done; exit 1"
    run_robot "/usr/bin/python3 $RUNTIME/recover_collision_after_estop_remote.py --go --confirm RECOVER_MINIMAL_COLLISION_ESCAPE"
    if [[ "$cmd" == recover-hard-zero ]]; then
      run_robot "/usr/bin/python3 $RUNTIME/trunk_servoj_remote.py --go --brake 0 0 0"
    fi
    ;;
  zero)
    run_robot "/usr/bin/python3 $RUNTIME/trunk_servoj_remote.py --go --brake 0 0 0"
    ;;
  bend)
    require_triple "$@"
    run_robot "/usr/bin/python3 $RUNTIME/trunk_servoj_remote.py --go --brake $1 $2 $3"
    ;;
  teach-left)
    run_robot "$RUNTIME/left_drag_release_remote.py --go --sensorless --allow-user-motion --confirm ENTER_SENSORLESS_LEFT_TEACH"
    ;;
  teach-right)
    run_robot "$RUNTIME/right_drag_scissors_remote.py --go --confirm ENTER_SENSORLESS_RIGHT_TEACH"
    ;;
  chassis-release)
    run_robot "/usr/bin/python3 $RUNTIME/chassis_brake_remote.py release --confirm RELEASE_CHASSIS_FOR_MANUAL_PUSH"
    ;;
  chassis-engage)
    run_robot "/usr/bin/python3 $RUNTIME/chassis_brake_remote.py engage --confirm ENGAGE_CHASSIS_BRAKE"
    ;;
  fixed-next-plant)
    if [[ $# -ne 1 ]] || [[ "$1" != MOVE_NEXT_PLANT_RIGHT_90_FORWARD_38CM_LEFT_90 ]]; then
      echo "usage: bash robot_ops.sh fixed-next-plant MOVE_NEXT_PLANT_RIGHT_90_FORWARD_38CM_LEFT_90 (historical token; transfer is 0.475 m)" >&2
      exit 2
    fi
    ensure_x86_route
    "$PYTHON_BIN" "$HERE/robot_ftp.py" put \
      "$HERE/fixed_next_plant_remote.py" \
      "$RUNTIME/fixed_next_plant_remote.py" put \
      "$HERE/row_transition_remote.py" \
      "$RUNTIME/row_transition_remote.py"
    ROBOT_TIMEOUT=120 run_robot "/usr/bin/python3 $RUNTIME/fixed_next_plant_remote.py --confirm MOVE_NEXT_PLANT_RIGHT_90_FORWARD_38CM_LEFT_90"
    ;;
  fixed-turn)
    if [[ $# -ne 2 ]] || [[ "$2" != FIXED_TURN_STANDALONE ]]; then
      echo "usage: bash robot_ops.sh fixed-turn turn-right-90|turn-left-90|turn-right-180|turn-left-180 FIXED_TURN_STANDALONE" >&2
      exit 2
    fi
    case "$1" in
      turn-right-90|turn-left-90|turn-right-180|turn-left-180) ;;
      *) echo "Unknown standalone turn: $1" >&2; exit 2 ;;
    esac
    ensure_x86_route
    "$PYTHON_BIN" "$HERE/robot_ftp.py" put \
      "$HERE/fixed_next_plant_remote.py" "$RUNTIME/fixed_next_plant_remote.py" put \
      "$HERE/row_transition_remote.py" "$RUNTIME/row_transition_remote.py" put \
      "$HERE/fixed_turn_remote.py" "$RUNTIME/fixed_turn_remote.py"
    ROBOT_TIMEOUT=120 run_robot "/usr/bin/python3 $RUNTIME/fixed_turn_remote.py $1 --confirm FIXED_TURN_STANDALONE"
    ;;
  row-transition)
    if [[ $# -ne 2 ]] || [[ "$2" != MOVE_ROW_STOWED_180_OR_35CM ]]; then
      echo "usage: bash robot_ops.sh row-transition ACTION MOVE_ROW_STOWED_180_OR_35CM (historical token; transfer is 0.475 m)" >&2
      exit 2
    fi
    case "$1" in
      turn-right-180|turn-left-180|shift-left-35cm|shift-right-35cm) ;;
      *) echo "Unknown row transition: $1" >&2; exit 2 ;;
    esac
    ensure_x86_route
    "$PYTHON_BIN" "$HERE/robot_ftp.py" put \
      "$HERE/fixed_next_plant_remote.py" "$RUNTIME/fixed_next_plant_remote.py" put \
      "$HERE/row_transition_remote.py" "$RUNTIME/row_transition_remote.py"
    ROBOT_TIMEOUT=120 run_robot "/usr/bin/python3 $RUNTIME/row_transition_remote.py $1 --confirm MOVE_ROW_STOWED_180_OR_35CM"
    ;;
  multi-plant-status)
    run_robot "/usr/bin/python3 $RUNTIME/multi_plant_nav_probe_remote.py"
    ;;
  multi-plant-stow-register)
    if [[ $# -ne 1 ]] || [[ "$1" != REGISTER_VISIBLE_NAVIGATION_STOW ]]; then
      echo "usage: bash robot_ops.sh multi-plant-stow-register REGISTER_VISIBLE_NAVIGATION_STOW" >&2
      exit 2
    fi
    run_robot "/usr/bin/python3 $RUNTIME/multi_plant_stow_remote.py register --confirm REGISTER_VISIBLE_NAVIGATION_STOW"
    ;;
  multi-plant-stow-plan)
    if [[ $# -ne 0 ]]; then
      echo "usage: bash robot_ops.sh multi-plant-stow-plan" >&2
      exit 2
    fi
    run_robot "/usr/bin/python3 $RUNTIME/multi_plant_stow_remote.py plan --save $RUNTIME/navigation_stow_plan.json"
    ;;
  multi-plant-stow-move)
    if [[ $# -ne 1 ]] || [[ "$1" != RETURN_ARMS_TO_NAVIGATION_STOW ]]; then
      echo "usage: bash robot_ops.sh multi-plant-stow-move RETURN_ARMS_TO_NAVIGATION_STOW" >&2
      exit 2
    fi
    run_robot "/usr/bin/python3 $RUNTIME/multi_plant_stow_remote.py move $RUNTIME/navigation_stow_plan.json --confirm RETURN_ARMS_TO_NAVIGATION_STOW"
    ;;
  multi-plant-nav-start)
    if [[ $# -ne 1 ]] || [[ "$1" != START_MULTI_PLANT_NAVIGATION ]]; then
      echo "usage: bash robot_ops.sh multi-plant-nav-start START_MULTI_PLANT_NAVIGATION" >&2
      exit 2
    fi
    ROBOT_TIMEOUT=300 run_robot "/usr/bin/python3 $RUNTIME/multi_plant_nav_remote.py start --map test_run_001 --confirm START_MULTI_PLANT_NAVIGATION"
    ;;
  multi-plant-discover)
    if [[ $# -ne 1 ]] || [[ "$1" != SCAN_HEAD_FOR_MULTI_PLANT ]]; then
      echo "usage: bash robot_ops.sh multi-plant-discover SCAN_HEAD_FOR_MULTI_PLANT" >&2
      exit 2
    fi
    start_native_capture_service
    PYTORCH_CUDA_ALLOC_CONF="$head_alloc_conf" \
      "$PYTHON_BIN" "$HERE/multi_plant_mission.py" discover \
        --confirm SCAN_HEAD_FOR_MULTI_PLANT
    ;;
  multi-plant-approach)
    if [[ $# -ne 2 ]] || [[ "$2" != MOVE_BASE_TO_SELECTED_PLANT ]]; then
      echo "usage: bash robot_ops.sh multi-plant-approach {LATEST|SESSION} MOVE_BASE_TO_SELECTED_PLANT" >&2
      exit 2
    fi
    MULTI_SESSION=$1
    if [[ "$MULTI_SESSION" == LATEST ]]; then
      MULTI_SESSION=$(readlink -f "$HERE/multi_plant_runs/LATEST" || true)
    fi
    if [[ -z "$MULTI_SESSION" ]] || [[ ! -f "$MULTI_SESSION/session.json" ]]; then
      echo "no valid multi-plant PLAN: $MULTI_SESSION" >&2
      exit 2
    fi
    PYTORCH_CUDA_ALLOC_CONF="$head_alloc_conf" \
      "$PYTHON_BIN" "$HERE/multi_plant_mission.py" approach "$MULTI_SESSION" \
        --confirm MOVE_BASE_TO_SELECTED_PLANT
    # The far target was only for chassis navigation.  Always obtain a new
    # calibrated close-range target before generating wrist viewpoints.
    "$0" four-view-plan FRAME_HEAD_FOR_PLANT
    ;;
  multi-plant-done)
    if [[ $# -ne 2 ]] || [[ "$2" != MARK_SELECTED_PLANT_DONE ]]; then
      echo "usage: bash robot_ops.sh multi-plant-done {LATEST|SESSION} MARK_SELECTED_PLANT_DONE" >&2
      exit 2
    fi
    MULTI_SESSION=$1
    if [[ "$MULTI_SESSION" == LATEST ]]; then
      MULTI_SESSION=$(readlink -f "$HERE/multi_plant_runs/LATEST" || true)
    fi
    if [[ -z "$MULTI_SESSION" ]] || [[ ! -f "$MULTI_SESSION/session.json" ]]; then
      echo "no valid multi-plant session: $MULTI_SESSION" >&2
      exit 2
    fi
    "$PYTHON_BIN" "$HERE/multi_plant_mission.py" done "$MULTI_SESSION" \
      --confirm MARK_SELECTED_PLANT_DONE
    ;;
  capture-start)
    ensure_x86_route
    start_native_capture_service
    # The native page owns only the temporary FFS sidecars.  Ensure an
    # interrupted plan/motion cannot leave that service and its recorder
    # holding deleted files on AGX.  The cleanup function is guarded by
    # NATIVE_CAPTURE_STARTED and does not touch resident RGB drivers.
    trap stop_native_capture_service INT TERM
    wait_for_camera_service
    echo "open ${AIM_URL%/}/"
    ;;
  capture-status)
    ensure_x86_route
    run_robot "$RUNTIME/native_manual_ctl.sh status"
    # The PID only proves that the web process is alive.  Print stream ages
    # and its startup/capture errors as well, so a dead right RGB/FFS stream
    # cannot be mistaken for a recovered camera.
    show_camera_health
    ;;
  capture-stop)
    ensure_x86_route
    run_robot "$RUNTIME/native_manual_ctl.sh stop"
    ;;
  four-view-plan)
    if [[ $# -ne 1 ]] || [[ "$1" != FRAME_HEAD_FOR_PLANT ]]; then
      echo "usage: bash robot_ops.sh four-view-plan FRAME_HEAD_FOR_PLANT" >&2
      exit 2
    fi
    ensure_x86_route
    # The production four-view workflow must not inherit experimental shell
    # overrides (for example side=45 or environment=0) from an old session.
    : "${PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG:=37.5}"
    : "${PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG:=95.0}"
    : "${PRE_CAMERA_USE_ENVIRONMENT:=1}"
    : "${PRE_CAMERA_PLANNING_MODE:=whole_body}"
    export PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG
    export PRE_CAMERA_USE_ENVIRONMENT PRE_CAMERA_PLANNING_MODE
    if [[ "$FOUR_VIEW_TRANSPORT" == "direct" || "$FOUR_VIEW_TRANSPORT" == "local" ]]; then
      echo "four-view 使用 coral-x86 RobotLib 有线直连 ${ROBOT_ENDPOINT:-${CORAL_X86_WIRED_HOST}:50051}"
      echo "使用 coral-x86 相机 HTTP 服务：${AIM_URL:-http://${CORAL_X86_WIRED_HOST}:8796}"
    fi
    # The capture service and RobotLib are reached over the wired link.
    start_native_capture_service
    wait_for_camera_service
    wait_for_hand_rgb
    PYTORCH_CUDA_ALLOC_CONF="$head_alloc_conf" \
      FOUR_VIEW_TRANSPORT="$FOUR_VIEW_TRANSPORT" \
      "$PYTHON_BIN" "$HERE/auto_dual_arm_four_view_2mm.py" plan \
        --aim "${AIM_URL:-http://${CORAL_X86_WIRED_HOST}:8796}" \
        --frame-head --head-confirm FRAME_HEAD_FOR_PLANT
    ;;
  greenhouse-six-plan|greenhouse-six-plan_v2)
    if [[ $# -ne 0 ]]; then
      echo "usage: bash robot_ops.sh greenhouse-six-plan" >&2
      exit 2
    fi
    if [[ "$cmd" == greenhouse-six-plan_v2 ]]; then
      SIX_ROOT="${GREENHOUSE_SIX_V2_RUN_ROOT:-${GREENHOUSE_SIX_RUN_ROOT:-$HERE/greenhouse_six_view_runs_v2}}"
      export GREENHOUSE_LAYER_Z_M="${GREENHOUSE_SIX_V2_LAYER_Z_M:-0.91,1.275,1.71}"
      export GREENHOUSE_EDGE_CLEARANCE_M="${GREENHOUSE_SIX_V2_EDGE_CLEARANCE_M:-0.10}"
    else
      SIX_ROOT="${GREENHOUSE_SIX_RUN_ROOT:-$HERE/greenhouse_six_view_runs}"
    fi
    SIX_SESSION="$SIX_ROOT/$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$SIX_SESSION"
    SIX_TARGET_ARG=()
    if [[ -n "${GREENHOUSE_TARGET_JSON:-}" ]]; then
      SIX_TARGET_ARG=(--target "$GREENHOUSE_TARGET_JSON")
    fi
    "$PYTHON_BIN" "$HERE/greenhouse_six_view_candidates.py" \
      --output "$SIX_SESSION/pre-camera_roll_flange_candidates.json" \
      "${SIX_TARGET_ARG[@]}"
    ln -sfn "$SIX_SESSION" "$SIX_ROOT/LATEST"
    cat > "$SIX_SESSION/session.json" <<EOF
{
      "state": "planned_not_moved",
      "variant": "$cmd",
  "view_count": 6,
  "view_order": ["lower_left", "lower_right", "middle_left", "middle_right", "upper_left", "upper_right"],
  "candidates": "$SIX_SESSION/pre-camera_roll_flange_candidates.json",
  "environment_collision": false,
  "motion_planning": "whole_body_sampled_rrt"
}
EOF
    echo "greenhouse six-view PLAN: $SIX_SESSION" >&2
    ;;
  greenhouse-six-view|greenhouse-six-view_v2)
    if [[ $# -ne 0 ]]; then
      echo "usage: bash robot_ops.sh greenhouse-six-view|greenhouse-six-view_v2" >&2
      exit 2
    fi
    ensure_x86_route
    if [[ "$cmd" == greenhouse-six-view_v2 ]]; then
      SIX_ROOT="${GREENHOUSE_SIX_V2_RUN_ROOT:-$HERE/greenhouse_six_view_runs_v2}"
      export GREENHOUSE_LAYER_Z_M="${GREENHOUSE_SIX_V2_LAYER_Z_M:-0.91,1.275,1.71}"
      export GREENHOUSE_EDGE_CLEARANCE_M="${GREENHOUSE_SIX_V2_EDGE_CLEARANCE_M:-0.10}"
      PLAN_MODE=greenhouse-six-plan_v2
    else
      SIX_ROOT="${GREENHOUSE_SIX_RUN_ROOT:-$HERE/greenhouse_six_view_runs}"
      PLAN_MODE=greenhouse-six-plan
    fi
    GREENHOUSE_SIX_RUN_ROOT="$SIX_ROOT" bash "$0" "$PLAN_MODE"
    SIX_SESSION=$(readlink -f "$SIX_ROOT/LATEST")
    export PRE_CAMERA_USE_ENVIRONMENT=0
    export PRE_CAMERA_PLANNING_MODE="${PRE_CAMERA_PLANNING_MODE:-whole_body_cached}"
    export ROBOTLIB_PATH="$HERE/../Pruning_GraspGenX/scripts/ee_pose"
    export PRE_CAMERA_MOVE_SCRIPT="$HERE/../Pruning_GraspGenX/scripts/ee_pose/move_pre_camera_sampled_rrt.py"
    start_native_capture_service
    start_parallel_capture_service
    wait_for_camera_service
    wait_for_hand_rgb
    SIX_PYTHON="${PRE_CAMERA_PYTHON:-$PYTHON_BIN}"
    "$PYTHON_BIN" "$HERE/autonomous_greenhouse_six_view.py" \
      "$SIX_SESSION/pre-camera_roll_flange_candidates.json" \
      --confirm MOVE_GREENHOUSE_SIX_VIEWS \
      --python "$PYTHON_BIN" --motion-python "$SIX_PYTHON"
    stop_parallel_capture_service
    ;;
  four-view-autonomous)
    if [[ $# -ne 1 ]] || [[ "$1" != MOVE_DUAL_ARM_4_VIEWS_2MM ]]; then
      echo "usage: bash robot_ops.sh four-view-autonomous MOVE_DUAL_ARM_4_VIEWS_2MM" >&2
      exit 2
    fi
    ensure_x86_route
    : "${PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG:=37.5}"
    : "${PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG:=95.0}"
    : "${PRE_CAMERA_USE_ENVIRONMENT:=1}"
    : "${PRE_CAMERA_PLANNING_MODE:=whole_body}"
    export PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG
    export PRE_CAMERA_USE_ENVIRONMENT PRE_CAMERA_PLANNING_MODE
    # Use the personal GitHub checkout for all RobotLib and motion helpers.
    # The controller is back on calibrated T0/flange semantics.
    export ROBOTLIB_PATH="/mnt/nova_ssd/offline_pruning_from_g32/Pruning_GraspGenX/scripts/ee_pose"
    export PRE_CAMERA_MOVE_SCRIPT="/mnt/nova_ssd/offline_pruning_from_g32/Pruning_GraspGenX/scripts/ee_pose/move_pre_camera_sampled_rrt.py"
    unset WHOLE_BODY_TCP_PROFILES_PATH
    # Run RobotLib helpers locally and connect to coral-x86 over the wired link.
    export FOUR_VIEW_TRANSPORT="$FOUR_VIEW_AUTONOMOUS_TRANSPORT"
    # Keep the original motion script, but run it with the local environment
    # that provides the required OMPL Python bindings.
    PRE_CAMERA_PYTHON="${PRE_CAMERA_PYTHON:-$PYTHON_BIN}"
    if [[ ! -x "$PRE_CAMERA_PYTHON" ]]; then
      echo "pre-camera Python is not executable: $PRE_CAMERA_PYTHON" >&2
      echo "set PRE_CAMERA_PYTHON to the graspgenx-cleanup interpreter" >&2
      exit 2
    fi
    start_native_capture_service
    wait_for_camera_service
    wait_for_hand_rgb
    echo "[1/3] 头部定位并生成四个法兰目标" >&2
    head_args=(--frame-head --head-confirm FRAME_HEAD_FOR_PLANT)
    if [[ -n "${LAB_FOUR_VIEW_SESSION:-}" ]]; then head_args=(); fi
    PYTORCH_CUDA_ALLOC_CONF="$head_alloc_conf" \
      "$PYTHON_BIN" "$HERE/auto_dual_arm_four_view_2mm.py" plan \
        --aim "${AIM_URL:-http://${CORAL_X86_WIRED_HOST}:8796}" \
        "${head_args[@]}"
    AUTO_SESSION=$(readlink -f "$HERE/auto_four_view_2mm_runs/LATEST")
    # Switch only the wrist capture endpoint after head localization.  The
    # stable 8796 service remains responsible for the head shot.
    if [[ "${POINTCLOUD_CAPTURE_PARALLEL:-0}" == 1 ]]; then
      stop_native_capture_service
    fi
    start_parallel_capture_service
    echo "[2/3] 双臂到位、四次拍摄" >&2
    set +e
    "$PYTHON_BIN" "$HERE/autonomous_four_view.py" "$AUTO_SESSION" \
      --candidates "$AUTO_SESSION/pre-camera_roll_flange_candidates.json" \
      --confirm MOVE_DUAL_ARM_4_VIEWS_2MM \
      --python "$PYTHON_BIN" \
      --motion-python "$PRE_CAMERA_PYTHON"
    four_view_rc=$?
    set -e
    stop_parallel_capture_service
    stop_native_capture_service
    trap - EXIT INT TERM
    if [[ "$four_view_rc" -ne 0 ]]; then
      exit "$four_view_rc"
    fi
    echo "[3/3] 完成：融合结果保留在 X86 model_inputs/fused（不回传 G38）" >&2
    ;;
  four-view-replan)
    if [[ $# -ne 1 ]] || [[ -z "$1" ]] || \
        [[ ! -f "$1/locator_head/plant_target.json" ]]; then
      echo "usage: bash robot_ops.sh four-view-replan SESSION" >&2
      echo "SESSION must contain locator_head/plant_target.json" >&2
      exit 2
    fi
    "$PYTHON_BIN" "$HERE/auto_dual_arm_four_view_2mm.py" \
      replan-existing "$1"
    ;;
  four-view-one)
    ensure_x86_route
    if [[ $# -ne 3 ]] || \
        [[ -z "$1" ]] || [[ ! -f "$1/session.json" ]] || \
        [[ ! "$2" =~ ^(left_near|right_near|left_side|right_side)$ ]] || \
        [[ "$3" != MOVE_DUAL_ARM_4_VIEWS_2MM ]]; then
      echo "usage: bash robot_ops.sh four-view-one PLAN {left_near|right_near|left_side|right_side} MOVE_DUAL_ARM_4_VIEWS_2MM" >&2
      exit 2
    fi
    "$PYTHON_BIN" "$HERE/auto_dual_arm_four_view_2mm.py" one "$1" "$2" \
      --go --confirm MOVE_DUAL_ARM_4_VIEWS_2MM
    ;;
  four-view-pair)
    ensure_x86_route
    if [[ $# -ne 3 ]] || [[ -z "$1" ]] || [[ ! -f "$1/session.json" ]] || \
        [[ "$2" != 1 && "$2" != 2 ]] || \
        [[ "$3" != MOVE_DUAL_ARM_4_VIEWS_2MM ]]; then
      echo "usage: bash robot_ops.sh four-view-pair SESSION {1|2} MOVE_DUAL_ARM_4_VIEWS_2MM" >&2
      exit 2
    fi
    "$PYTHON_BIN" "$HERE/auto_dual_arm_four_view_2mm.py" pair "$1" "$2" \
      --go --confirm MOVE_DUAL_ARM_4_VIEWS_2MM
    ;;
  four-view-stage)
    ensure_x86_route
    if [[ $# -ne 2 ]] || [[ -z "$1" ]] || \
        [[ "$2" != MOVE_DUAL_ARM_4_VIEWS_2MM ]]; then
      echo "usage: bash robot_ops.sh four-view-stage {LATEST|SESSION} MOVE_DUAL_ARM_4_VIEWS_2MM" >&2
      exit 2
    fi
    STAGE_SESSION=$1
    if [[ "$STAGE_SESSION" == LATEST ]]; then
      STAGE_SESSION=$(readlink -f "$HERE/auto_four_view_2mm_runs/LATEST" || true)
    fi
    if [[ -z "$STAGE_SESSION" ]] || [[ ! -f "$STAGE_SESSION/session.json" ]]; then
      echo "no valid completed PLAN: $STAGE_SESSION" >&2
      echo "run four-view-plan first, then use four-view-stage LATEST ..." >&2
      exit 2
    fi
    echo "using PLAN=$STAGE_SESSION"
    "$PYTHON_BIN" "$HERE/auto_dual_arm_four_view_2mm.py" staged "$STAGE_SESSION" \
      --go --confirm MOVE_DUAL_ARM_4_VIEWS_2MM
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac
