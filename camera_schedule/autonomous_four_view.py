#!/usr/bin/env python3
"""Run the complete four-view capture sequence without a web button.

The caller is expected to have an AGX SSH tunnel in its environment.  The
pre-camera motion helper remains the authority for IK, collision checks, and
execution; this file only coordinates its two hold points with native FFS
captures and the existing fusion command.  At each hold point the left and
right ``/shoot`` requests are submitted concurrently; the capture service's
timing is recorded so server-side serialization is visible.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

from timing_debug import StageTimer, write_report


HERE = Path(__file__).resolve().parent
DEFAULT_MOVE = Path(os.environ.get(
    "PRE_CAMERA_MOVE_SCRIPT",
    str(HERE.parent / "Pruning_GraspGenX" / "scripts" / "ee_pose" /
        "move_pre_camera_sampled_rrt.py"),
))
STAGE_MARKER = "Views 1+2 reached."
CONFIRM = "MOVE_DUAL_ARM_4_VIEWS_2MM"


def validate_candidate_geometry(path: Path) -> None:
    """Reject stale candidate JSON before any robot motion is started."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        rows = data["camera_views"]
        by_label = {row["label"]: row for row in rows.values()}
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise RuntimeError(f"invalid four-view candidate metadata: {path}") from exc
    expected = {
        "left_near": (37.5, 0.09, "middle_lower"),
        "right_near": (-37.5, 0.09, "middle_lower"),
        "left_side": (95.0, 0.10, "middle_upper"),
        "right_side": (-95.0, 0.10, "middle_upper"),
    }
    for label, (angle, clearance, band) in expected.items():
        row = by_label.get(label)
        if row is None or abs(float(row.get("azimuth_deg")) - angle) > 0.25:
            raise RuntimeError(
                f"stale four-view candidate {path}: {label} angle is not "
                f"{angle:+.1f} deg; rerun four-view-plan")
        edge = row.get("plant_edge_distance_from_center_m")
        radius = row.get("radius_m")
        if edge is None or radius is None or not abs(float(radius) - float(edge) - clearance) <= 1e-4:
            raise RuntimeError(f"invalid ray-to-mask edge or clearance for {label}; rerun four-view-plan")
        if abs(float(row.get("requested_edge_clearance_m")) - clearance) > 1e-4:
            raise RuntimeError(
                f"stale four-view candidate {path}: {label} clearance is not "
                f"{clearance:.3f} m; rerun four-view-plan")
        if row.get("height_band") != band:
            raise RuntimeError(
                f"invalid four-view height band for {label}: "
                f"{row.get('height_band')!r}; rerun four-view-plan")


def run_capture(python_bin: str, session: Path, label: str, camera: str) -> None:
    command = [
        python_bin,
        str(HERE / "manual_left_three_view.py"),
        "capture",
        str(session),
        label,
        "--cam",
        camera,
    ]
    result = subprocess.run(command, check=False, env=os.environ.copy())
    if result.returncode:
        raise RuntimeError(
            f"capture {label} failed with exit code {result.returncode}")


def run_capture_pair(python_bin: str, session: Path,
                     left_label: str, right_label: str) -> None:
    if os.environ.get("POINTCLOUD_CAPTURE_PARALLEL", "0").lower() in (
            "1", "true", "yes", "on"):
        # The opt-in X86 pair endpoint keeps AGX native_left/native_right
        # resident and records both outputs atomically in the session.
        result = subprocess.run([
            python_bin, str(HERE / "manual_left_three_view.py"),
            "capture-pair", str(session), left_label, right_label,
            "--aim", os.environ["AIM_URL"],
        ], check=False, env=os.environ.copy())
        if result.returncode:
            raise RuntimeError(
                f"parallel pair {left_label}/{right_label} failed with exit code "
                f"{result.returncode}")
        return
    # Stable default: the deployed 8796 service serializes /shoot requests.
    for label, camera in ((left_label, "left"), (right_label, "right")):
        run_capture(python_bin, session, label, camera)


def create_capture_session(python_bin: str) -> Path:
    result = subprocess.run(
        [python_bin, str(HERE / "manual_left_three_view.py"),
         "new", "--views", "4"],
        capture_output=True,
        text=True,
        check=False,
        env=os.environ.copy(),
    )
    if result.returncode:
        detail = (result.stderr or result.stdout)[-1200:]
        raise RuntimeError(
            f"could not create capture session ({result.returncode}): {detail}")
    lines = [line.strip() for line in result.stdout.splitlines() if line.strip()]
    if not lines:
        raise RuntimeError("capture session command returned no session path")
    session = Path(lines[-1]).resolve()
    if not (session / "session.json").is_file():
        raise RuntimeError(f"capture session manifest is missing: {session}")
    return session


def read_until_stage_one(process: subprocess.Popen[str]) -> str:
    """Forward the motion process output and stop at its hold-point prompt."""
    output = []
    marker_index = 0
    while True:
        char = process.stdout.read(1) if process.stdout else ""
        if not char:
            break
        sys.stdout.write(char)
        sys.stdout.flush()
        output.append(char)
        if char == STAGE_MARKER[marker_index]:
            marker_index += 1
            if marker_index == len(STAGE_MARKER):
                break
        else:
            marker_index = 1 if char == STAGE_MARKER[0] else 0
    return "".join(output)


def finish_motion(process: subprocess.Popen[str]) -> str:
    chunks = []
    if process.stdout is not None:
        while True:
            chunk = process.stdout.read(1)
            if not chunk:
                break
            chunks.append(chunk)
            sys.stdout.write(chunk)
            sys.stdout.flush()
    process.wait()
    tail = "".join(chunks)
    if process.returncode:
        detail = tail.strip()[-1800:]
        raise RuntimeError(
            f"pre-camera motion failed with exit code {process.returncode}: "
            f"{detail}")
    return tail or ""


def run(args: argparse.Namespace) -> None:
    started = time.monotonic()
    timings = []
    if args.confirm != CONFIRM:
        raise SystemExit(f"拒绝自主运动：需要 --confirm {CONFIRM}")
    session = Path(args.session).resolve()
    if not (session / "session.json").is_file():
        raise SystemExit(f"invalid four-view PLAN session: {session}")
    candidates = Path(args.candidates).resolve()
    if not candidates.is_file():
        raise SystemExit(f"pre-camera candidates not found: {candidates}")
    validate_candidate_geometry(candidates)

    python_bin = args.python or sys.executable
    motion_python = args.motion_python or python_bin
    if not os.path.isfile(motion_python) or not os.access(motion_python, os.X_OK):
        raise SystemExit(f"motion Python is not executable: {motion_python}")
    env = os.environ.copy()
    env["PRE_CAMERA_CANDIDATES_PATH"] = str(candidates)
    # Four-view motion is protected by a target-specific plant/pot cloud.  A
    # missing or stale obstacle is an error, not permission to move with only
    # self-collision enabled.
    session_state = session / "session.json"
    if not session_state.is_file():
        raise RuntimeError("four-view PLAN session.json is missing")
    state = json.loads(session_state.read_text(encoding="utf-8"))
    obstacle = state.get("pre_camera_obstacle_remote")
    use_obstacle = os.environ.get(
        "PRE_CAMERA_USE_ENVIRONMENT", "1").lower() in (
            "1", "true", "yes", "on")
    if use_obstacle:
        if not (isinstance(obstacle, str)
                and obstacle.startswith("/home/corenetic/")):
            raise RuntimeError(
                "PRE_CAMERA_USE_ENVIRONMENT=1 requires a target-specific "
                "pre-camera obstacle in PLAN session.json")
        env["PRE_CAMERA_POINT_CLOUD_PATH"] = obstacle
        # The sampled mover registers the target cloud as obstacle 17.
        env["PRE_CAMERA_POINT_CLOUD_OBSTACLE_ID"] = "17"
        env["POINT_CLOUD_OBSTACLE_ID"] = "17"
        print(f"预相机环境障碍：{obstacle}", flush=True)
    else:
        print("预相机环境障碍：disabled（保持原有自碰撞检查）", flush=True)
    env.setdefault("FOUR_VIEW_TRANSPORT", "direct")
    env.setdefault("AGX_HOP_DONE", "1")
    env["PYTHONUNBUFFERED"] = "1"
    # Pre-plan both motion stages before moving the robot.  Deferring stage 2
    # until the first capture saves a little wall time, but can leave the robot
    # at views 1+2 when a later target is unreachable.  Operators can opt in
    # to the overlap explicitly after validating a target set.
    env.setdefault("PRE_CAMERA_PLAN_DURING_CAPTURE", "0")
    if os.environ.get("POINTCLOUD_DEBUG", "0").lower() not in (
            "0", "false", "no", "off"):
        env["PRE_CAMERA_DEBUG"] = "1"
    # The manual capture CLI otherwise auto-hops from g10 to AGX on every
    # invocation.  The parent robot_ops process already owns that tunnel.
    os.environ.update(env)
    timer = StageTimer("autonomous.create_capture_session")
    capture_session = create_capture_session(python_bin)
    timings.append(timer.stop())
    print(f"采集会话：{capture_session}", flush=True)
    move_command = [
        motion_python,
        str(Path(args.move_script).resolve()),
        "MOVE",
    ]
    print(f"运动脚本：{Path(args.move_script).resolve()}", flush=True)
    print("启动全身采样预相机运动；第1/2组到位后自动拍照。",
          flush=True)
    motion_env = dict(env)
    # Firmware upgrades can take longer to settle a waypoint; do not abort a
    # nearly-complete motion after the old 20 s budget.
    motion_env.setdefault("WAYPOINT_TIMEOUT", "45")
    motion_env.setdefault("PRE_CAMERA_FINAL_TIMEOUT", "20")
    motion_env.setdefault("PRE_CAMERA_FINAL_RETRIES", "3")
    # Sparse depth returns and thin tomato leaves need a larger controller
    # clearance than the old 15 mm default; keep the target cloud itself
    # unchanged and enlarge only RobotLib's collision margin.
    motion_env.setdefault("ENV_COLLISION_DISTANCE", "0.000001")
    motion_env.setdefault("WHOLE_BODY_IK_WORKERS", "8")
    # Eight IK processes each spawning four BLAS threads wastes CPU time.
    # Restrict only the motion child, not the GPU model service environment.
    for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        motion_env[variable] = os.environ.get("WHOLE_BODY_IK_BLAS_THREADS", "1")
    process = subprocess.Popen(
        move_command,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=0,
        env=motion_env,
    )
    output_pool = None
    try:
        first_output = read_until_stage_one(process)
        if STAGE_MARKER not in first_output:
            finish_motion(process)
            raise RuntimeError("双臂运动未到达第1/2组保持点")

        # Drain planning output while the capture CLI runs. Otherwise a full
        # stdout pipe can block the background planner until capture ends.
        output_pool = ThreadPoolExecutor(max_workers=1,
                                         thread_name_prefix="motion-output")
        motion_result = output_pool.submit(finish_motion, process)

        print("\n第1/2组已到位，自动拍摄 left_front/right_front…", flush=True)
        timer = StageTimer("autonomous.capture_pair_1")
        run_capture_pair(python_bin, capture_session,
                         "left_front", "right_front")
        timings.append(timer.stop())
        if process.stdin is None:
            raise RuntimeError("motion process stdin is unavailable")
        process.stdin.write("\n")
        process.stdin.flush()
        print(
            "已发送第3/4组继续信号；等待第二组规划成功并校验实时状态漂移后执行。",
            flush=True,
        )
        motion_result.result()

        print("第3/4组已到位，自动拍摄 left_side/right_side…", flush=True)
        timer = StageTimer("autonomous.capture_pair_2")
        run_capture_pair(python_bin, capture_session,
                         "left_side", "right_side")
        timings.append(timer.stop())
    except BaseException:
        if process.poll() is None:
            process.kill()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pass
        raise
    finally:
        if output_pool is not None:
            output_pool.shutdown(wait=True)

    print("四张原始点云已完成，开始调用现有 X86 融合流程…", flush=True)
    timer = StageTimer("autonomous.fuse")
    fuse_command = [python_bin, str(HERE / "manual_left_three_view.py"),
                    "fuse", str(capture_session), "--no-pull"]
    if env.get("PRUNING_CAPTURE_LOCAL") == "1":
        fuse_command.extend(("--mode", "plant-clean-fused"))
    fuse = subprocess.run(
        fuse_command,
        check=False,
        env=env,
    )
    if fuse.returncode:
        raise RuntimeError(f"four-view fuse failed with exit code {fuse.returncode}")
    timings.append(timer.stop())
    write_report(capture_session / "timing_autonomous.json", started, timings,
                 command="autonomous_four_view",
                 total_seconds=round(sum(row["seconds"] for row in timings), 3),
                 motion_planning_and_execution="excluded",
                 note="motion subprocess wall time is intentionally absent")
    print(f"自主四视角完成；融合结果已发布：{capture_session}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("session", type=Path)
    parser.add_argument("--candidates", required=True, type=Path)
    parser.add_argument("--confirm", required=True)
    parser.add_argument("--move-script", type=Path, default=DEFAULT_MOVE)
    parser.add_argument("--python", dest="python")
    parser.add_argument("--motion-python")
    run(parser.parse_args())


if __name__ == "__main__":
    main()
