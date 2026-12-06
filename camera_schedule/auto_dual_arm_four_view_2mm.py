#!/usr/bin/env python3
"""Head-locate a tomato plant, then stage two dual-arm view pairs.

The four requested azimuths are:

* left arm:  a configurable near angle (default +37.5 deg) and side angle
* right arm: matching negative near and side angles

``plan`` can perform a finite, explicitly-confirmed head-only framing scan,
captures the settled head camera, performs the established YOLO-World +
MobileSAM + green/depth localization, and exports four calibrated flange
targets.  It never enables or moves an arm; the later autonomous executor
normally uses the sampled whole-body planner and plans the waist/trunk plus
the two arms together.  ``PRE_CAMERA_PLANNING_MODE=fixed_trunk_arm_only``
remains available only as an explicit diagnostic fallback.
For plants near the arm reach boundary, set
``PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG=60`` to use an oblique side fallback.
If the two near targets collide at the final posture, set
``PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG=60`` for a wider near pair.
For a plant that is close to the robot's self-collision envelope, increase
``PRE_CAMERA_NEAR_RADIUS_SCALE`` (and, when needed,
``PRE_CAMERA_SIDE_RADIUS_SCALE``) to keep the two arms separated.

``pair`` requires an exact confirmation phrase and moves left then right to
only one reviewed pair.  It does not capture, fuse, return the arms, or invoke
``manual_left_three_view.py``.  The operator keeps the established one-shot
capture/fuse commands unchanged between pair 1 and pair 2.  PLAN can build a
target-specific plant/pot cloud for pre-camera collision checks.
The production ``robot_ops.sh`` entry enables
``PRE_CAMERA_USE_ENVIRONMENT=1`` and supplies a target-specific plant/pot
cloud.  The explicit ``0`` setting remains available only for offline
diagnostics; no scissors collision primitive is added here.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import cv2
import numpy as np

# AGX uses the archived final whole-body calibration stored on its SSD.
os.environ.setdefault(
    "PRE_CAMERA_CONFIG_ROOT",
    "/mnt/nova_ssd/offline_pruning_from_g32/calibration_x86_final/config",
)
import auto_left_native_three_view as old
import export_pre_camera_flange_candidates as pre_camera
import three_view_fast as three
from timing_debug import StageTimer, enabled as timing_enabled, write_report


HERE = Path(__file__).resolve().parent
CORAL_X86_WIRED_HOST = os.environ.get("CORAL_X86_WIRED_HOST", "192.168.11.3")
DEFAULT_AIM = os.environ.get(
    "AIM_URL", f"http://{CORAL_X86_WIRED_HOST}:8796")
REMOTE_DIR = "/home/corenetic/pruning_runtime"
REMOTE_HELPER = REMOTE_DIR + "/dual_arm_four_view_2mm_remote.py"
REMOTE_HEAD_HELPER = REMOTE_DIR + "/head_frame_remote.py"
CONFIRM = "MOVE_DUAL_ARM_4_VIEWS_2MM"
HEAD_CONFIRM = "FRAME_HEAD_FOR_PLANT"
EXPECTED_ORDER = ["left_near", "right_near", "left_side", "right_side"]
PAIR_LABELS = {
    1: ("left_near", "right_near"),
    2: ("left_side", "right_side"),
}
HEAD_PITCH_LIMIT = (-0.31416, 0.523599)
HEAD_YAW_LIMIT = (-1.53589, 1.53589)
MIN_CUDA_FREE_MB = 3072
HEAD_PREVIEW_TIMEOUT = float(os.environ.get(
    "PRE_CAMERA_HEAD_PREVIEW_TIMEOUT", "8.0"))
HEAD_PREVIEW_ATTEMPTS = int(os.environ.get(
    "PRE_CAMERA_HEAD_PREVIEW_ATTEMPTS", "4"))
HEAD_PRESERVE_CENTERED = os.environ.get(
    "PRE_CAMERA_PRESERVE_CENTERED_HEAD", "1").lower() in (
        "1", "true", "yes", "on")
MIN_CUDA_FREE_MB = 3072
DIRECT_ROBOTLIB_PATH = os.environ.get(
    "ROBOTLIB_PATH",
    str(HERE.parent / "Pruning_GraspGenX" / "scripts" / "ee_pose"),
)
DIRECT_ROBOTLIB_EXPECTED = os.path.join(
    DIRECT_ROBOTLIB_PATH, "RobotLib.cpython-310-x86_64-linux-gnu.so")
DIRECT_CACHE_DIR = HERE / "auto_four_view_2mm_cached_plans"
PRE_CAMERA_FILENAME = "pre-camera_roll_flange_candidates.json"
PRE_CAMERA_OBSTACLE_REMOTE_ROOT = \
    "/home/corenetic/pruning_data/aim_run/auto_four_view_2mm_obstacles"
BUILD_PRE_CAMERA_OBSTACLE = os.environ.get(
    "PRE_CAMERA_USE_ENVIRONMENT", "1").lower() in (
        "1", "true", "yes", "on")


def pre_camera_output_for(session: Path) -> Path:
    """Keep live targets with the run unless an override is explicit."""
    configured = os.environ.get("PRE_CAMERA_CANDIDATES_PATH")
    return Path(configured).expanduser() if configured else session / PRE_CAMERA_FILENAME


def direct_transport() -> bool:
    return os.environ.get("FOUR_VIEW_TRANSPORT", "direct").lower() in (
        "direct", "local")


def direct_env():
    env = dict(os.environ)
    env["ROBOTLIB_PATH"] = DIRECT_ROBOTLIB_PATH
    env["ROBOTLIB_EXPECTED"] = DIRECT_ROBOTLIB_EXPECTED
    env["ROBOT_ENDPOINT"] = os.environ.get(
        "ROBOT_ENDPOINT", f"{CORAL_X86_WIRED_HOST}:50051")
    env["FOUR_VIEW_CACHE_DIR"] = str(DIRECT_CACHE_DIR)
    return env


def write_json(path: Path, value) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False),
                    encoding="utf-8")


def _write_binary_ply(path: Path, points: np.ndarray) -> None:
    """Write base-frame obstacle points in RobotLib's binary PLY format."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if points.shape[0] < 100:
        raise RuntimeError("pre-camera plant obstacle contains too few points")
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {points.shape[0]}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "end_header\n"
    ).encode("ascii")
    with path.open("wb") as stream:
        stream.write(header)
        stream.write(points.tobytes(order="C"))





def build_pre_camera_obstacle(head_local: Path, location: dict,
                              session: Path) -> tuple[Path, str, int]:
    """Build and upload a conservative plant/pot obstacle for camera motion.

    The obstacle uses the final radial geometry mask, not the raw YOLO box or
    the full service cloud.  This keeps chairs/background out while protecting
    the leaves and pot that the camera arms must pass around.
    """
    # New plans use the exact cloud from height calculation. Do not silently
    # replace it with a differently cropped legacy cloud or synthetic pot ROI.
    from plant_pot_height import REVISION
    height_report = location.get("plant_pot_height")
    canonical = head_local / "plant_pot_obstacle.npz"
    if not isinstance(height_report, dict) or height_report.get("revision") != REVISION or not canonical.is_file():
        raise RuntimeError("rerun four-view-plan: plant/pot height collision cloud is missing or stale")
    with np.load(canonical) as packed:
        points = np.asarray(packed["points"], dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 100 or not np.isfinite(points).all():
        raise RuntimeError("invalid plant/pot collision cloud")
    if (abs(float(points[:, 2].min()) - float(height_report["bottom_z_m"])) > 1e-5
            or abs(float(points[:, 2].max()) - float(height_report["top_z_m"])) > 1e-5):
        raise RuntimeError("collision cloud and height metadata do not match")
    local = session / "pre_camera_plant_obstacle.ply"
    local.parent.mkdir(parents=True, exist_ok=True)
    _write_binary_ply(local, points)
    remote = f"{PRE_CAMERA_OBSTACLE_REMOTE_ROOT}/{session.name}.ply"
    old.robot_command(f"mkdir -p {shlex.quote(PRE_CAMERA_OBSTACLE_REMOTE_ROOT)}",
                      timeout=60, check=True)
    subprocess.run([
        sys.executable, str(HERE / "robot_ftp.py"), "put", str(local), remote,
    ], check=True, timeout=180)
    print(f"  高度/障碍同源：has_pot={height_report['has_pot']}, "
          f"bottom={height_report['bottom_z_m']:.3f}, "
          f"H={height_report['total_height_m']:.3f}; 35%/65%", flush=True)
    return local, remote, len(points)



def read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def publish_latest_plan(session: Path) -> None:
    """Atomically expose the newest complete PLAN without shell copy/paste."""
    latest = session.parent / "LATEST"
    temporary = session.parent / f".LATEST.{os.getpid()}"
    temporary.unlink(missing_ok=True)
    temporary.symlink_to(session.name, target_is_directory=True)
    os.replace(temporary, latest)


def invalidate_latest_plan(out_root: Path) -> None:
    """Prevent a failed new PLAN from silently reusing an older session."""
    latest = out_root.resolve() / "LATEST"
    if latest.is_symlink():
        latest.unlink()


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def cached_plan_x86_path(session: Path) -> str:
    if not session.name.replace("_", "").isdigit():
        raise RuntimeError(f"unsafe plan session name: {session.name}")
    if direct_transport():
        return str(DIRECT_CACHE_DIR / (session.name + ".json"))
    return REMOTE_DIR + "/cached_four_view_plans/" + session.name + ".json"


def require_matching_planner(state: dict) -> None:
    expected = state.get("planner_helper_sha256")
    current = file_sha256(HERE / "dual_arm_four_view_2mm_remote.py")
    if expected is None:
        # Backward compatibility for plans created before helper pinning.
        upload_helpers()
        return
    if expected != current:
        raise RuntimeError(
            "planner helper changed after PLAN; rerun four-view-plan so MOVE "
            "cannot execute a cached path with different geometry/code")

def require_cuda_headroom(stage: str):
    import torch

    if not torch.cuda.is_available():
        raise RuntimeError("G38 CUDA is unavailable; refusing slow CPU YOLO/SAM")
    free_bytes, total_bytes = torch.cuda.mem_get_info(0)
    free_mb = int(free_bytes // (1024 * 1024))
    total_mb = int(total_bytes // (1024 * 1024))
    report = {"stage": stage, "logical_gpu": 0,
              "free_mb": free_mb, "total_mb": total_mb,
              "minimum_free_mb": MIN_CUDA_FREE_MB}
    print(f"G38显存检查({stage})：{free_mb}/{total_mb} MiB 可用", flush=True)
    if free_mb < MIN_CUDA_FREE_MB:
        raise RuntimeError(
            f"G38所选GPU只剩 {free_mb}MiB，低于 {MIN_CUDA_FREE_MB}MiB；"
            "等待服务器任务释放显存后重试，不回退到CPU")
    return report


def upload_helpers() -> None:
    # Planning may run locally in direct mode, but capture fusion still runs
    # on coral-x86.  Always refresh the exporter there so a stale x86 copy
    # cannot reintroduce the old arm/glare filtering behavior.
    # robot_ftp imports Paramiko, which is installed in the active
    # graspgenx-cleanup environment but not in /usr/bin/python3 on g10.
    command = [sys.executable, str(HERE / "robot_ftp.py"),
               "put", str(HERE / "export_manual_four_clean.py"),
               REMOTE_DIR + "/export_manual_four_clean.py",
               "put", str(HERE / "head_frame_remote.py"),
               REMOTE_HEAD_HELPER]
    if not direct_transport():
        command += ["put", str(HERE / "dual_arm_four_view_2mm_remote.py"), REMOTE_HELPER,
                    "put", str(HERE / "api_view_plan_remote.py"),
                    REMOTE_DIR + "/api_view_plan_remote.py",
                    ]
    else:
        print("直连模式：本机 RobotLib；同步 X86 点云清理器。", flush=True)
    subprocess.run(command, check=True, timeout=180)



def remote_head_json(arguments, timeout=90.0):
    quoted = " ".join(shlex.quote(str(value)) for value in arguments)
    command = (f"cd {shlex.quote(REMOTE_DIR)} && timeout {int(timeout)} "
               f"python3 {shlex.quote(Path(REMOTE_HEAD_HELPER).name)} {quoted}")
    result = old.robot_command(command, timeout=timeout + 30, check=False)
    output = (result.stdout or "") + "\n" + (result.stderr or "")
    if "JSONSTART" not in output or "JSONEND" not in output:
        raise RuntimeError(
            f"head helper failed ({result.returncode}): {output[-1800:]}")
    report = json.loads(output.split("JSONSTART", 1)[1]
                        .split("JSONEND", 1)[0])
    if result.returncode:
        raise RuntimeError(
            f"head helper returned {result.returncode}: {output[-1400:]}")
    return report


def fetch_head_preview(aim: str, destination: Path):
    url = (aim.rstrip("/") + "/snap?cam=head&t="
           + urllib.parse.quote(str(time.time_ns())))
    last = None
    started = time.perf_counter()
    for _attempt in range(max(1, HEAD_PREVIEW_ATTEMPTS)):
        try:
            with urllib.request.urlopen(url, timeout=HEAD_PREVIEW_TIMEOUT) as response:
                payload = response.read()
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(payload)
            image = cv2.imread(str(destination), cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError("head preview is not a decodable JPEG")
            print(
                f"[HEAD_FRAME_TIMING] preview attempt={_attempt + 1} "
                f"elapsed={time.perf_counter() - started:.2f}s",
                flush=True)
            return image
        except (OSError, RuntimeError, urllib.error.URLError) as exc:
            last = exc
            time.sleep(0.5)
    raise RuntimeError(
        f"head preview did not become ready after {HEAD_PREVIEW_ATTEMPTS} "
        f"attempts/{time.perf_counter() - started:.1f}s: {last}")


def select_green_plant_box(image):
    """Fast CPU-only framing box anchored on the central green plant.

    This is deliberately not the semantic localisation result.  It only
    steers the head before the one final YOLO+MobileSAM+depth pass.  Skin and
    grey robot hardware are rejected by the established colour cue, so a hand
    near the plant does not force repeated GPU inference during framing.
    """
    from ffs_rgb_cutout import colour_cues

    h, w = image.shape[:2]
    vegetation, _skin, _hsv = colour_cues(image)
    mask = cv2.morphologyEx(
        vegetation.astype(np.uint8), cv2.MORPH_OPEN,
        np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    count, _labels, stats, centres = cv2.connectedComponentsWithStats(mask, 8)
    minimum_area = max(80, int(0.00012 * h * w))
    rows = []
    for component in range(1, count):
        x, y, bw, bh, area = [int(v) for v in stats[component]]
        cx, cy = [float(v) for v in centres[component]]
        if area < minimum_area or not (0.12 * w <= cx <= 0.88 * w):
            continue
        centre_penalty = 1.0 + 1.5 * ((cx - 0.5*w) / w) ** 2
        rows.append({
            "xyxy": [x, y, x + bw, y + bh],
            "area": area, "centre": [cx, cy],
            # A green component touching the left/right image edge is often
            # the greenhouse wall or tape joined to a leaf.  Keep it as a
            # fallback when no interior component exists, but do not let its
            # large area dominate an otherwise centred plant.
            "touches_horizontal_edge": bool(x <= 0 or x + bw >= w),
            "score": area / centre_penalty,
        })
    if not rows:
        raise RuntimeError("CPU green framing found no central plant component")
    interior_rows = [row for row in rows
                     if not row["touches_horizontal_edge"]]
    selection_rows = interior_rows or rows
    anchor = max(selection_rows, key=lambda row: row["score"])
    ax0, ay0, ax1, ay1 = anchor["xyxy"]
    ex0, ex1 = ax0 - .12*w, ax1 + .12*w
    ey0, ey1 = ay0 - .18*h, ay1 + .22*h
    associated = [row for row in selection_rows
                  if row["area"] >= max(minimum_area, .01 * anchor["area"])
                  and ex0 <= row["centre"][0] <= ex1
                  and ey0 <= row["centre"][1] <= ey1]
    x0 = min(row["xyxy"][0] for row in associated)
    y0 = min(row["xyxy"][1] for row in associated)
    x1 = max(row["xyxy"][2] for row in associated)
    y1 = max(row["xyxy"][3] for row in associated)
    # Green ends around the pot rim.  A small downward allowance keeps the pot
    # in view without using orange/skin-like pixels from a nearby hand.
    x_pad = int(round(.015 * w))
    y1 += int(round(.07 * h))
    box = [max(0, x0 - x_pad), max(0, y0),
           min(w, x1 + x_pad), min(h, y1)]
    return box, {
        "source": "CPU green connected components (framing only)",
        "component_count": len(rows),
        "associated_components": len(associated),
        "anchor": anchor,
    }


def inspect_head_frame(image, path: Path, pitch_yaw, index: int):
    row = {
        "index": index,
        "image": str(path),
        "head_pitch_yaw_rad": [float(v) for v in pitch_yaw],
        "detected": False,
        "complete": False,
    }
    # A CPU-only green silhouette check handles the common case where the
    # current head pose is already centered.  This avoids loading/running the
    # semantic detector before deciding whether any head motion is needed.
    # Bottom clipping is acceptable here when the plant is centered and the
    # pot is visible; downstream geometry already records the clipped edge.
    fast_candidate = None
    try:
        fast_box, fast_selection = select_green_plant_box(image)
        h, w = image.shape[:2]
        fx0, fy0, fx1, fy1 = fast_box
        fast_area = max(0.0, (fx1 - fx0) * (fy1 - fy0) / float(w * h))
        fast_centre = math.hypot(
            .5 * (fx0 + fx1) - .5 * w,
            .5 * (fy0 + fy1) - .52 * h,
        ) / math.hypot(w, h)
        from ffs_rgb_cutout import pot_anchor
        px, py, pw, ph = pot_anchor(image)
        pot_cx, pot_cy = px + .5 * pw, py + .5 * ph
        fast_pot_inside = bool(fx0 <= pot_cx <= fx1 and fy0 <= pot_cy <= fy1)
        fast_margins = (fx0 / w, fy0 / h, (w - fx1) / w, (h - fy1) / h)
        fast_centered = bool(
            .04 <= fast_area <= .78 and fast_centre <= .08
            and fast_pot_inside and fast_margins[0] >= .03
            and fast_margins[1] >= .03 and fast_margins[2] >= .03
            and fast_margins[3] >= 0.0)
        if fast_centered:
            row.update({
                "detected": True,
                "complete": True,
                "usable_target": True,
                "detector": "CPU green centered fast path",
                "box_xyxy": fast_box,
                "selection": fast_selection,
                "edge_margins_fraction_ltrb": [round(float(v), 5)
                                                 for v in fast_margins],
                "minimum_edge_margin_fraction": round(float(min(fast_margins)), 5),
                "area_fraction": round(float(fast_area), 5),
                "centre_distance_normalized": round(float(fast_centre), 5),
                "pot_inside_box": True,
                "pot_center_xy": [round(float(pot_cx), 1),
                                  round(float(pot_cy), 1)],
            })
            debug = image.copy()
            cv2.rectangle(debug, (fx0, fy0), (fx1, fy1), (0, 200, 0), 3)
            cv2.imwrite(str(path.with_name(path.stem + "_checked.jpg")), debug)
            return row
        # If the green silhouette is already close to the optical centre,
        # preserve that pose even when the pot detector is clipped or a
        # nearby hand prevents the stricter pot-in-box test.  A later full
        # YOLO/MobileSAM/depth pass still remains authoritative for geometry;
        # this guard only prevents a low-confidence framing correction from
        # moving a good current view to a fallback edge pose.
        if (HEAD_PRESERVE_CENTERED and fast_area >= 0.015
                and fast_centre <= 0.14
                and fast_margins[0] >= 0.01 and fast_margins[2] >= 0.01):
            fast_candidate = (fast_box, fast_selection, fast_area,
                              fast_centre, fast_margins, pot_cx, pot_cy)
    except Exception:
        # The semantic detector remains the authoritative fallback when the
        # cheap green cue is ambiguous or unavailable.
        pass
    if fast_candidate is not None:
        fast_box, fast_selection, fast_area, fast_centre, fast_margins, pot_cx, pot_cy = fast_candidate
        row.update({
            "detected": True,
            "complete": True,
            "usable_target": True,
            "detector": "CPU green centered preserve guard",
            "box_xyxy": fast_box,
            "selection": fast_selection,
            "edge_margins_fraction_ltrb": [round(float(v), 5)
                                             for v in fast_margins],
            "minimum_edge_margin_fraction": round(float(min(fast_margins)), 5),
            "area_fraction": round(float(fast_area), 5),
            "centre_distance_normalized": round(float(fast_centre), 5),
            "pot_inside_box": False,
            "pot_center_xy": [round(float(pot_cx), 1), round(float(pot_cy), 1)],
        })
        debug = image.copy()
        x0, y0, x1, y1 = [int(v) for v in fast_box]
        cv2.rectangle(debug, (x0, y0), (x1, y1), (0, 180, 255), 3)
        cv2.imwrite(str(path.with_name(path.stem + "_checked.jpg")), debug)
        return row
    # Use the semantic detector for the framing decision. Green connected
    # components alone are not a plant detector: in this lab the wall, safety
    # tape and robot parts contain large green regions. It was the reason the
    # previous run left a good view and spun through 40 fallback poses.
    try:
        box, selection = three.select_head_plant_box(image, imgsz=640)
        row["detector"] = "YOLO potted-plant"
    except Exception as exc:
        if "out of memory" in str(exc).lower():
            memory = ""
            try:
                import torch
                free, total = torch.cuda.mem_get_info(0)
                memory = (f" (CUDA 当前可用 {free // (1024 * 1024)} / "
                          f"{total // (1024 * 1024)} MiB)")
            except Exception:
                pass
            raise RuntimeError(
                "AGX CUDA 显存不足，头部植株检测未执行"
                f"{memory}；检查同时运行的 GPU 任务后重试。"
            ) from exc
        row["detector_error"] = f"{type(exc).__name__}: {exc}"
        row["error"] = "semantic detector did not produce a trusted plant box"
        return row
    h, w = image.shape[:2]
    x0, y0, x1, y1 = box
    margins = [x0 / w, y0 / h, (w - x1) / w, (h - y1) / h]
    min_margin = min(margins)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    green = ((hsv[..., 0] >= 25) & (hsv[..., 0] <= 105)
             & (hsv[..., 1] >= 18))
    green_fraction = float(green[y0:y1, x0:x1].mean()) if x1 > x0 and y1 > y0 else 0.0
    try:
        from ffs_rgb_cutout import pot_anchor
        px, py, pw, ph = pot_anchor(image)
        pot_cx, pot_cy = px + .5 * pw, py + .5 * ph
        pot_inside = bool(x0 <= pot_cx <= x1 and y0 <= pot_cy <= y1)
    except Exception:
        pot_inside = False
        pot_cx = pot_cy = float("nan")
    area_fraction = max(0.0, (x1-x0)*(y1-y0)/float(w*h))
    centre_distance = math.hypot(.5*(x0+x1)-.5*w,
                                 .5*(y0+y1)-.52*h) / math.hypot(w,h)
    # The four-view envelope is also the collision envelope.  Do not accept a
    # box touching any image edge: the next stage cannot infer a missing leaf
    # extent safely from a clipped RGB frame.  The bounded head refinement
    # will move the head a small amount before the formal capture.
    normal_edges = all(float(margin) >= .03 for margin in margins)
    # A centered plant whose only clipped edge is the bottom is already a
    # useful head frame: the later geometry stage explicitly handles the
    # observed boundary. Requiring every margin here caused unnecessary head
    # moves and several expensive detector passes.
    centered_bottom_clip = bool(
        .03 <= area_fraction <= .78 and centre_distance <= .08
        and green_fraction >= .06 and pot_inside
        and margins[0] >= .03 and margins[1] >= .03
        and margins[2] >= .03 and margins[3] >= 0.0)
    usable = bool(.03 <= area_fraction <= .78 and centre_distance <= .34
                  and green_fraction >= .06 and pot_inside
                  and (normal_edges or centered_bottom_clip))
    row.update({
        "detected": True,
        "usable_target": usable,
        "box_xyxy": box,
        "selection": selection,
        "edge_margins_fraction_ltrb": [round(float(v), 5) for v in margins],
        "minimum_edge_margin_fraction": round(float(min_margin), 5),
        "green_fraction_in_box": round(green_fraction, 5),
        "pot_inside_box": pot_inside,
        "pot_center_xy": [round(float(pot_cx), 1), round(float(pot_cy), 1)]
        if math.isfinite(pot_cx) else None,
        "area_fraction": round(area_fraction, 5),
        "centre_distance_normalized": round(centre_distance, 5),
        "complete": usable,
    })
    debug = image.copy()
    colour = (0, 200, 0) if row["complete"] else (0, 165, 255)
    cv2.rectangle(debug, (x0, y0), (x1, y1), colour, 3)
    cv2.putText(debug,
                f"pitch={pitch_yaw[0]:+.3f} margin={min_margin:.3f}",
                (18, 34), cv2.FONT_HERSHEY_SIMPLEX, .8, colour, 2,
                cv2.LINE_AA)
    cv2.imwrite(str(path.with_name(path.stem + "_checked.jpg")), debug)
    return row


def clamp(value, limits):
    return max(limits[0], min(limits[1], float(value)))


def centred_head_target(row, image_shape):
    """Convert box-centre image error into a bounded head pitch/yaw update."""
    h, w = image_shape[:2]
    x0, y0, x1, y1 = row["box_xyxy"]
    u, v = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    # Calibrated head K is fx=689.55, fy=689.94 at 1280x720.  Expressing it
    # as image fractions also works if the preview transport is resized.
    fx, fy = 0.538712 * w, 0.958248 * h
    right = math.atan2(u - 0.5 * w, fx)
    down = math.atan2(v - 0.50613 * h, fy)
    old_pitch, old_yaw = row["head_pitch_yaw_rad"]
    # Positive Monte02 pitch looks down.  Positive yaw looks toward image
    # left, hence the minus sign for a target appearing to the right.
    dp = max(-0.30, min(0.30, down))
    dy = max(-0.55, min(0.55, -right))
    return [
        clamp(old_pitch + dp, (HEAD_PITCH_LIMIT[0] + .01,
                               HEAD_PITCH_LIMIT[1] - .01)),
        clamp(old_yaw + dy, (HEAD_YAW_LIMIT[0] + .03,
                             HEAD_YAW_LIMIT[1] - .03)),
    ]


def frame_head(args, session: Path):
    if not args.frame_head or args.head_confirm != HEAD_CONFIRM:
        raise RuntimeError(
            "finite head movement requires --frame-head "
            f"--head-confirm {HEAD_CONFIRM}")
    framing = session / "head_framing"
    framing.mkdir(parents=True, exist_ok=True)
    status = remote_head_json(["status"])
    current = status["head_before_pitch_yaw_rad"]
    attempts = []
    motion_count = 0

    # A failed/aborted previous run may have left the head looking sideways.
    # Re-centre once before asking the detector anything; otherwise a front
    # plant is genuinely absent from the image and fallback search is wasted.
    if abs(float(current[1])) > 0.80:
        nominal = [0.35, 0.0]
        remote_head_json([
            "move", f"{nominal[0]:.8f}", f"{nominal[1]:.8f}",
            "--go", "--confirm", HEAD_CONFIRM,
        ])
        motion_count += 1
        time.sleep(0.35)
        current = nominal

    # Inspect the current pose first. A correctly framed plant causes no head
    # movement at all. If visible but clipped/off-centre, image feedback moves
    # both pitch and yaw directly instead of blindly scanning a grid.
    image_path = framing / "attempt_00_current.jpg"
    image = fetch_head_preview(args.aim, image_path)
    attempts.append(inspect_head_frame(image, image_path, current, 0))
    if attempts[-1].get("usable_target"):
        report = {"selected": attempts[-1], "attempts": attempts,
                  "head_motion_count": 0}
        write_json(framing / "framing.json", report)
        return report

    # At most two small image-feedback corrections. Once a semantic plant box
    # is usable, lock it; never launch a broad search merely because a leaf
    # touches the image edge.
    for _refinement in range(2):
        row = attempts[-1]
        if row.get("usable_target"):
            report = {"selected": row, "attempts": attempts,
                      "head_motion_count": motion_count}
            write_json(framing / "framing.json", report)
            return report
        if not row.get("detected"):
            break
        pitch, yaw = centred_head_target(row, image.shape)
        previous = row["head_pitch_yaw_rad"]
        if max(abs(pitch - previous[0]), abs(yaw - previous[1])) < 0.015:
            break
        remote_head_json([
            "move", f"{pitch:.8f}", f"{yaw:.8f}",
            "--go", "--confirm", HEAD_CONFIRM,
        ])
        motion_count += 1
        time.sleep(0.35)
        image_path = framing / (
            f"attempt_{len(attempts):02d}_feedback_"
            f"p{pitch:+.2f}_y{yaw:+.2f}.jpg")
        image = fetch_head_preview(args.aim, image_path)
        row = inspect_head_frame(image, image_path, [pitch, yaw], len(attempts))
        attempts.append(row)
        if row.get("usable_target"):
            report = {"selected": row, "attempts": attempts,
                      "head_motion_count": motion_count}
            write_json(framing / "framing.json", report)
            return report

    # No trusted box was seen. Use only a short finite fallback (three poses).
    # This is recovery, not an exhaustive grid, and it never performs an
    # extra feedback move after finding a semantic candidate.
    visited = {
        (round(float(row["head_pitch_yaw_rad"][0]), 2),
         round(float(row["head_pitch_yaw_rad"][1]), 2))
        for row in attempts
    }
    candidates = [(pitch, yaw) for pitch, yaw in (
        (0.28, 0.0), (0.10, -0.35), (0.10, 0.35))]
    for pitch, yaw in candidates:
        if (round(pitch, 2), round(yaw, 2)) in visited:
            continue
        remote_head_json([
            "move", f"{pitch:.8f}", f"{yaw:.8f}",
            "--go", "--confirm", HEAD_CONFIRM,
        ])
        motion_count += 1
        time.sleep(0.35)
        image_path = framing / (
            f"attempt_{len(attempts):02d}_fallback_"
            f"p{pitch:+.2f}_y{yaw:+.2f}.jpg")
        image = fetch_head_preview(args.aim, image_path)
        row = inspect_head_frame(image, image_path, [pitch, yaw], len(attempts))
        attempts.append(row)
        if row.get("usable_target"):
            report = {"selected": row, "attempts": attempts,
                      "head_motion_count": motion_count}
            write_json(framing / "framing.json", report)
            return report
    # A detected-but-clipped box is not sufficient to stop the finite search:
    # that was the cause of recent bottom-of-frame plants.  If every finite
    # pose remains clipped, keep the best detected pose and let the downstream
    # ray code use the explicit clipped-frame boundary policy.
    detected_rows = [row for row in attempts if row.get("detected")]
    # If every pose is clipped, preserve the most centered plant first.  The
    # old edge-margin-first ranking could deliberately choose a pose far from
    # the image center just because it retained more border pixels.
    best = min(
        detected_rows,
        key=lambda row: (
            row.get("centre_distance_normalized", float("inf")),
            -row.get("minimum_edge_margin_fraction", -1.0),
            -row.get("area_fraction", 0.0),
        ),
        default=None,
    )
    report = {"selected": best, "attempts": attempts,
              "clipped_fallback": best is not None and
              not best.get("usable_target", False),
              "head_motion_count": motion_count}
    write_json(framing / "framing.json", report)
    if best is None:
        raise RuntimeError(
            "有限二维头部取景未检测到植株；"
            f"请检查 {framing} 后重试")
    return report

def remote_json(arguments, timeout=900.0):
    if direct_transport():
        result = subprocess.run(
            [sys.executable, str(HERE / "dual_arm_four_view_2mm_remote.py"),
             *map(str, arguments)], capture_output=True, text=True,
            timeout=timeout + 30, env=direct_env(), cwd=str(HERE))
    else:
        quoted = " ".join(shlex.quote(str(value)) for value in arguments)
        command = (f"cd {shlex.quote(REMOTE_DIR)} && timeout {int(timeout)} "
                   f"python3 {shlex.quote(Path(REMOTE_HELPER).name)} {quoted}")
        result = old.robot_command(command, timeout=timeout + 30, check=False)
    output = (result.stdout or "") + "\n" + (result.stderr or "")
    if "JSONSTART" not in output or "JSONEND" not in output:
        raise RuntimeError(
            f"remote helper failed ({result.returncode}): {output[-2400:]}")
    report = json.loads(output.split("JSONSTART", 1)[1]
                        .split("JSONEND", 1)[0])
    if result.returncode:
        raise RuntimeError(
            f"remote helper returned {result.returncode}: {output[-1800:]}")
    return report


def plan_remote_arguments(location: dict, remote_plan_path: str | None = None):
    target = location.get("view_target_base_xyz", location["target_base_xyz"])
    arguments = ["plan"] + [f"{float(v):.9f}" for v in target]
    q10 = location.get("plant_base_q10_xyz")
    q90 = location.get("plant_base_q90_xyz")
    if (isinstance(q10, list) and len(q10) == 3 and
            isinstance(q90, list) and len(q90) == 3):
        arguments += ["--plant-z-range", f"{float(q10[2]):.9f}",
                      f"{float(q90[2]):.9f}"]
    if remote_plan_path:
        arguments += ["--save-plan", remote_plan_path]
    return target, arguments


def validate_plan(plan: dict) -> None:
    views = plan.get("views", [])
    labels = [row.get("view") for row in views]
    if labels != EXPECTED_ORDER:
        raise RuntimeError(f"unexpected four-view order: {labels}")
    for row in views:
        low, high = row["requested_interval_deg"]
        actual = float(row["actual_azimuth_deg"])
        if not low - 0.5 <= actual <= high + 0.5:
            raise RuntimeError(
                f"{row['view']} actual azimuth {actual} outside {low, high}")
        if float(row["aim_error_deg"]) > 3.0:
            raise RuntimeError(f"{row['view']} aim error exceeds 3deg")
        elevation = float(row.get("actual_elevation_deg", 999.0))
        roll = float(row.get("requested_roll_deg", 999.0))
        if abs(elevation) > 12.5 or abs(roll) > 20.5:
            raise RuntimeError(
                f"{row['view']} is too tilted for horizontal FFS capture: "
                f"elevation={elevation:.1f}deg, roll={roll:.1f}deg")
        if len(row.get("target_base_flange_xyz_wxyz", [])) != 7:
            raise RuntimeError(f"{row['view']} has no valid flange target")
        if int(row.get("path_samples_2mm", 0)) < 1:
            raise RuntimeError(f"{row['view']} has no checked 2mm path")
        view_target = row.get("view_target_base_xyz")
        if not isinstance(view_target, list) or len(view_target) != 3:
            raise RuntimeError(f"{row['view']} has no height-band target")
    if plan.get("return_planned") is not False:
        raise RuntimeError("this staged test must not plan an automatic return")
    pairs = plan.get("pair_paths", [])
    if [row.get("pair") for row in pairs] != [1, 2]:
        raise RuntimeError("cached synchronized pair paths are missing")
    for row in pairs:
        dense = row.get("dense_combined_q19", [])
        if not dense or any(len(point) != 19 for point in dense):
            raise RuntimeError(f"pair {row.get('pair')} cached q19 path is invalid")
        if not row.get("simultaneous_collision_checked"):
            raise RuntimeError(f"pair {row.get('pair')} was not jointly checked")


def print_plan(plan: dict) -> None:
    print("\n== 双臂四视角 2 mm 规划（未移动） ==")
    print(f"  头部定位目标: {plan['target_base_xyz']} m")
    for index, row in enumerate(plan["views"], 1):
        print(
            f"  {index}. {row['view']:10s} {row['side']:5s}  "
            f"方位 {row['actual_azimuth_deg']:+6.1f}°  "
            f"距离 {row['actual_radius_m']:.3f}m  "
            f"仰角 {row['actual_elevation_deg']:+5.1f}°  "
            f"滚转 {row['requested_roll_deg']:+5.1f}°  "
            f"对准误差 {row['aim_error_deg']:.2f}°  "
            f"2mm样本 {row['path_samples_2mm']}"
        )
        print(f"     高度层={row.get('height_band')}  "
              f"对准z={row['view_target_base_xyz'][2]:.3f}m")
        print(f"     q={row['endpoint_q7']}")
    print("  分组: pair 1 = left_near + right_near；"
          "pair 2 = left_side + right_side")
    for pair in plan["pair_paths"]:
        print(f"  pair {pair['pair']} 缓存同步q19：{pair['dense_samples']}点，"
              "已逐点做双臂组合碰撞检查")
    print("  按要求不规划也不自动执行返回；第二组拍完后保持现场状态。")
    print("  已注册本目标植株/花盆点云；未添加额外剪刀碰撞体。")


def generic_capture_check(result: dict, expected_camera: str) -> None:
    if result.get("camera") != expected_camera:
        raise RuntimeError(
            f"capture returned {result.get('camera')}, expected {expected_camera}")
    if result.get("ffs_profile") != "native":
        raise RuntimeError(f"{expected_camera} capture is not native FFS")
    if result.get("image_shape") != [800, 1280]:
        raise RuntimeError(
            f"{expected_camera} capture is not 1280x800: "
            f"{result.get('image_shape')}")
    acceptance = result.get("capture_acceptance", {})
    if not acceptance.get("accepted"):
        raise RuntimeError(f"motion gate rejected capture: {acceptance}")


def move_target(side: str, pose, go: bool, plant_target, expected_camera):
    arguments = ["move", side] + [f"{float(v):.10f}" for v in pose]
    arguments += ["--plant-target"] + [
        f"{float(v):.10f}" for v in plant_target]
    arguments += ["--expected-camera"] + [
        f"{float(v):.10f}" for v in expected_camera]
    if go:
        arguments += ["--go", "--confirm", CONFIRM]
    return remote_json(arguments, timeout=420.0)


def upload_cached_plan(session: Path) -> str:
    local = session / "view_plan.json"
    if not local.is_file():
        raise RuntimeError(f"missing cached plan: {local}")
    if direct_transport():
        destination = DIRECT_CACHE_DIR / (session.name + ".json")
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(local.read_text(encoding="utf-8"), encoding="utf-8")
        return str(destination)
    remote_dir = REMOTE_DIR + "/cached_four_view_plans"
    remote = remote_dir + "/" + session.name + ".json"
    old.robot_command(f"mkdir -p {shlex.quote(remote_dir)}",
                      timeout=60, check=True)
    subprocess.run([
        "/usr/bin/python3", str(HERE / "robot_ftp.py"),
        "put", str(local), remote,
    ], check=True, timeout=180)
    return remote


def cached_plan_for_move(session: Path) -> str:
    state_path = session / "session.json"
    if state_path.is_file():
        remote = read_json(state_path).get("remote_cached_plan")
        if isinstance(remote, str):
            if direct_transport() and remote.startswith(str(DIRECT_CACHE_DIR)):
                return remote
            if (not direct_transport() and
                    remote.startswith(REMOTE_DIR + "/cached_four_view_plans/")):
                return remote
    return upload_cached_plan(session)


def move_cached_pair(session: Path, pair_number: int):
    remote_plan = cached_plan_for_move(session)
    return remote_json([
        "cached-pair", remote_plan, str(pair_number),
        "--go", "--confirm", CONFIRM,
    ], timeout=900.0)


def move_cached_stage(session: Path, state_path: Path, state: dict):
    """Keep one RobotLib process alive across the operator pause."""
    remote_plan = cached_plan_for_move(session)
    env = dict(os.environ)
    env["ROBOT_TIMEOUT"] = "3660"
    if direct_transport():
        proc_args = [sys.executable, str(HERE / "dual_arm_four_view_2mm_remote.py"),
                     "cached-stage", remote_plan, "--go", "--confirm", CONFIRM]
        env.update(direct_env())
        env["ROBOT_TIMEOUT"] = "3660"
    else:
        command = (
            f"cd {shlex.quote(REMOTE_DIR)} && timeout 3600 python3 "
            f"{shlex.quote(Path(REMOTE_HELPER).name)} cached-stage "
            f"{shlex.quote(remote_plan)} --go --confirm {CONFIRM}")
        proc_args = ["/usr/bin/python3", str(HERE / "robot.py"),
                     "--interactive", "--", command]
    proc = subprocess.Popen(proc_args,
        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, bufsize=1, env=env,
        cwd=str(HERE))
    output = []
    pair1_done = False
    enter_sent = False
    try:
        assert proc.stdout is not None
        for line in proc.stdout:
            output.append(line)
            print(line, end="", flush=True)
            marker = line.strip()
            if marker == "STAGE_PAIR1_DONE" and not pair1_done:
                pair1_done = True
                state["state"] = "pair1_positioned"
                state["pair1_completed_unix"] = time.time()
                write_json(state_path, state)
            if marker == "STAGE_WAITING_FOR_ENTER" and not enter_sent:
                print("\n第一组已到位；X86 RobotLib 连接和双臂使能保持不断。")
                print("请在另一个 G38 终端拍 left_front 和 right_front。")
                input("两张都成功后直接按 Enter 切换第二组；Ctrl-C 取消：")
                if proc.stdin is None:
                    raise RuntimeError("interactive robot stdin is unavailable")
                proc.stdin.write("\n")
                proc.stdin.flush()
                enter_sent = True
                state["state"] = "moving_pair2"
                write_json(state_path, state)
        returncode = proc.wait(timeout=30)
    except BaseException:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        raise
    text_output = "".join(output)
    if returncode or "JSONSTART" not in text_output or "JSONEND" not in text_output:
        raise RuntimeError(
            f"persistent staged helper failed ({returncode}): "
            f"{text_output[-2400:]}")
    return json.loads(text_output.split("JSONSTART", 1)[1]
                      .split("JSONEND", 1)[0])


def teach(side: str):
    return remote_json(["teach", side, "--confirm", CONFIRM], timeout=60.0)


def verify_remote_capture(remote_out: str, target):
    return remote_json(
        ["verify-capture", remote_out] + [f"{float(v):.9f}" for v in target],
        timeout=90.0)


def make_remote_session(session_name: str) -> str:
    if not session_name.replace("_", "").isdigit():
        raise RuntimeError(f"unsafe session name: {session_name}")
    remote = ("/home/corenetic/pruning_data/aim_run/"
              f"auto_four_view_2mm_sessions/{session_name}")
    old.robot_command(
        f"mkdir -p {shlex.quote(remote + '/sources')}",
        timeout=60, check=True)
    return remote


def link_remote_capture(remote_session: str, remote_out: str, view_name: str):
    source = Path(remote_out)
    if not str(source).startswith("/home/corenetic/pruning_data/aim_run/"):
        raise RuntimeError(f"unsafe capture path: {source}")
    destination = f"{remote_session}/sources/{view_name}"
    old.robot_command(
        f"test ! -e {shlex.quote(destination)} && "
        f"ln -s {shlex.quote(str(source))} {shlex.quote(destination)}",
        timeout=60, check=True)
    return destination


def fuse_remote(remote_session: str, target) -> str:
    x, y, z = [float(v) for v in target]
    bounds = [x - .30, x + .30, y - .30, y + .30,
              max(.015, z - .50), z + .50]
    values = " ".join(shlex.quote(f"{v:.8f}") for v in bounds)
    command = (
        "/usr/bin/python3 /home/corenetic/pruning_runtime/"
        f"export_manual_four_clean.py {shlex.quote(remote_session)} "
        f"--bounds {values}")
    old.robot_command(command, timeout=600, check=True)
    return remote_session + "/coral_plant_clean"


def plan(args) -> None:
    started = time.monotonic()
    timings = []
    out_root = args.out_root.resolve()
    invalidate_latest_plan(out_root)
    session = out_root / time.strftime("%Y%m%d_%H%M%S")
    session.mkdir(parents=True, exist_ok=False)
    if direct_transport():
        print("[1/5] 准备本机腕部相机标定", flush=True)
    else:
        print("[1/5] 上传X86只读规划器和相机标定", flush=True)
    timer = StageTimer("plan.upload_helpers")
    upload_helpers()
    timings.append(timer.stop())
    target_box = None
    lab_session = os.environ.get("LAB_FOUR_VIEW_SESSION")
    if lab_session:
        import shutil

        mission = Path(lab_session).resolve()
        state = read_json(mission / "session.json")
        if state["state"] != "base_arrived_requires_close_relocalization":
            raise RuntimeError("lab four-view requires a verified approach")
        verified = Path(state.get("verified_head_dir", mission / "verify_2"))
        target_box = read_json(verified / "target.json")["box_xyxy"]
        head_local = session / "locator_head"
        shutil.copytree(verified / "head_capture", head_local)
        head_capture_timing = {"seconds": 0.0}
        print(f"沿用到位复核的同一株和头部拍摄：{verified}", flush=True)
        framing = None
    else:
        framing = None
        if args.frame_head:
            print("[2/5] 有限头部取景：检测后微调到植株居中且保留花盆", flush=True)
            timer = StageTimer("plan.head_framing")
            framing = frame_head(args, session)
            timings.append(timer.stop())
        else:
            print("[2/5] 跳过头部取景，使用当前 head 姿态", flush=True)
        print("[3/5] 头相机正式拍照（左右臂不动）", flush=True)
        timer = StageTimer("plan.head_capture")
        head_remote = old.shoot_remote(args.aim, "head")
        head_capture_timing = timer.stop()
        timings.append(head_capture_timing)
        head_local = session / "locator_head"
        timer = StageTimer("plan.head_pull")
        # Online localisation consumes exactly these three remote files.  Keep
        # this minimal even when transport falls back through the AGX tunnel.
        # The x86 minimal endpoint intentionally supports hand-camera captures
        # only. Head localization must use the bundle endpoint because its frame
        # is the original profile and has no minimal native bundle.
        old.pull_capture(head_remote["out"], head_local,
                         session.name + "_head", minimal=False, aim=args.aim)
        timings.append(timer.stop())

    # The capture service writes its own breakdown into meta.json.  Compare it
    # with the client-side HTTP duration so network/queue overhead is visible
    # instead of attributing the whole request to the sensor.
    service_meta_path = head_local / "meta.json"
    if service_meta_path.is_file():
        service_meta = read_json(service_meta_path)
        service_timings = service_meta.get("timings_sec", {})
        service_total = service_timings.get("合计")
        if service_total is not None:
            service_total = float(service_total)
            service_capture = float(service_meta.get("capture_seconds") or 0.0)
            service_agx = float(
                service_timings.get("AGX抓帧和原版CUDA过滤") or 0.0)
            head_capture_timing.update({
                "service_capture_seconds": service_capture,
                "service_prepare_and_filter_seconds": service_meta.get(
                    "prepare_and_filter_seconds"),
                "service_agx_capture_filter_seconds": service_agx,
                "service_agx_to_x86_seconds": service_timings.get(
                    "AGX到X86回传"),
                "service_x86_write_seconds": service_timings.get(
                    "X86落盘和网页"),
                "service_pipeline_seconds": service_total,
                "client_minus_service_seconds": round(
                    head_capture_timing["seconds"] - service_total, 3),
            })
            if timing_enabled():
                print(
                    "[TIMING] plan.head_capture.service: "
                    f"capture={service_capture:.3f}s "
                    f"agx_pipeline={service_agx:.3f}s "
                    f"service_total={service_total:.3f}s "
                    f"client_minus_service={head_capture_timing['client_minus_service_seconds']:.3f}s",
                    flush=True)

    print("[4/5] YOLO-World + MobileSAM + 绿色结构深度粗定位",
          flush=True)
    timer = StageTimer("plan.yolo_mobilesam_depth_localization")
    location = three.locate_fast(head_local, "head", target_box=target_box)
    timings.append(timer.stop())
    three.print_location(location)
    if "target_base_xyz" not in location:
        raise RuntimeError("头相机数据没有 RobotLib 基座系目标")
    if location.get("canopy_complete_for_dynamic_views") is False:
        print(
            "提示：YOLO/MobileSAM 框外存在同深度绿色冠层；已自动补入"
            "视角距离几何，不中止后续四视角流程。",
            flush=True,
        )
    # Do not reject a useful target merely because a leaf tip or the bottom of
    # the pot touches the fixed-FOV image edge. ``locate_fast`` already uses
    # the inner green structural band and the dominant depth cluster; for
    # view planning it is enough that the pot/main-stem region was observed.
    # Full-canopy completeness is a reconstruction concern, not a pose
    # targeting requirement.

    print("[5/5] 四个目标相机位姿转换为腕滚法兰位姿（不做IK/运动规划）",
          flush=True)
    timer = StageTimer("plan.export_flange_candidates")
    pre_camera_output = pre_camera_output_for(session)
    candidates = pre_camera.export_candidates(
        head_local / "plant_target.json", pre_camera_output)
    timings.append(timer.stop())
    for view_name, view in candidates["camera_views"].items():
        print(
            f"  {view_name}: azimuth={view['azimuth_deg']:+.1f}deg, "
            f"center_radius={view['radius_m']:.3f}m, "
            f"edge_extent={view.get('plant_edge_distance_from_center_m')}, "
            f"edge_clearance={view['effective_edge_clearance_m']:.3f}m",
            flush=True,
        )
    target = location.get("view_target_base_xyz", location["target_base_xyz"])

    obstacle_local = obstacle_remote = None
    obstacle_points = 0
    if BUILD_PRE_CAMERA_OBSTACLE:
        print("[4.5/4] 生成并上传植株/花盆环境障碍点云", flush=True)
        obstacle_timer = StageTimer("plan.pre_camera_obstacle")
        obstacle_local, obstacle_remote, obstacle_points = \
            build_pre_camera_obstacle(head_local, location, session)
        timings.append(obstacle_timer.stop())
        print(
            f"  四视角规划将启用植株障碍：{obstacle_points} points -> "
            f"{obstacle_remote}", flush=True)
    else:
        print("[4.5/4] 跳过植株环境障碍点云（保持原有自碰撞检查）",
              flush=True)

    write_json(session / "target.json", location)
    session_candidates = session / PRE_CAMERA_FILENAME
    if pre_camera_output.resolve() != session_candidates.resolve():
        write_json(session_candidates, candidates)
    state = {
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "created_unix": time.time(),
        "aim_url": args.aim,
        "state": "camera_flange_targets_generated_not_planned",
        "target_base_xyz": target,
        "pre_camera_candidates": str(session_candidates),
        "view_order": EXPECTED_ORDER,
        "method": ("head locate + four camera poses + calibrated "
                   "camera-to-wrist-roll flange conversion; no IK/path plan"),
        "arm_motion_planning_performed": False,
        "arm_ik_checked": False,
        "arm_collision_checked": False,
        "additional_point_cloud_collision": BUILD_PRE_CAMERA_OBSTACLE,
        "pre_camera_obstacle_local": (str(obstacle_local)
                                       if obstacle_local else None),
        "pre_camera_obstacle_remote": obstacle_remote,
        "pre_camera_obstacle_points": obstacle_points,
        "additional_scissors_collision": False,
        "built_in_collision_kept_enabled": True,
        "sources": [],
        "head_framing": framing,
    }
    write_json(session / "session.json", state)
    write_report(session / "timing_plan.json", started, timings,
                 command="auto_dual_arm_four_view.plan",
                 total_seconds=round(sum(row["seconds"] for row in timings), 3),
                 arm_motion_planning_and_execution="excluded",
                 note=("finite head framing before capture"
                       if args.frame_head else
                       "head framing skipped; current head pose is used"))
    publish_latest_plan(session)
    print(f"\n四个腕滚法兰目标已写入本次会话：{session_candidates}")
    if pre_camera_output.resolve() != session_candidates.resolve():
        print(f"显式配置的位姿输出：{pre_camera_output}")
    debug_image = head_local / "plant_target_debug.jpg"
    if debug_image.is_file():
        print(f"可选定位检查图：{debug_image}")
    print("未调用双臂IK、路径规划或运动接口；没有使能或移动左右臂。")


def replan_existing(args) -> None:
    """Reuse head localisation and export flange targets without RobotLib."""
    session = args.session.resolve()
    location_path = session / "locator_head" / "plant_target.json"
    if not location_path.is_file():
        raise RuntimeError(f"existing head localisation is missing: {location_path}")
    location = read_json(location_path)
    target = location.get("view_target_base_xyz", location.get("target_base_xyz"))
    if not isinstance(target, list) or len(target) != 3:
        raise RuntimeError(
            "existing plant_target.json has no usable overview target")
    print("复用已有头图和植株定位；不连接RobotLib，不做IK或运动规划。", flush=True)
    pre_camera_output = pre_camera_output_for(session)
    candidates = pre_camera.export_candidates(location_path, pre_camera_output)
    obstacle_local = obstacle_remote = None
    obstacle_points = 0
    if BUILD_PRE_CAMERA_OBSTACLE:
        obstacle_local, obstacle_remote, obstacle_points = \
            build_pre_camera_obstacle(session / "locator_head", location, session)
    write_json(session / "target.json", location)
    session_candidates = session / PRE_CAMERA_FILENAME
    if pre_camera_output.resolve() != session_candidates.resolve():
        write_json(session_candidates, candidates)
    state = {
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "created_unix": time.time(),
        "aim_url": args.aim,
        "state": "camera_flange_targets_generated_not_planned",
        "target_base_xyz": target,
        "pre_camera_candidates": str(session_candidates),
        "view_order": EXPECTED_ORDER,
        "method": ("reuse existing head locate + four camera poses + calibrated "
                   "camera-to-wrist-roll flange conversion; no IK/path plan"),
        "arm_motion_planning_performed": False,
        "arm_ik_checked": False,
        "arm_collision_checked": False,
        "replanned_from_existing_head_capture": True,
        "additional_point_cloud_collision": BUILD_PRE_CAMERA_OBSTACLE,
        "pre_camera_obstacle_local": (str(obstacle_local)
                                       if obstacle_local else None),
        "pre_camera_obstacle_remote": obstacle_remote,
        "pre_camera_obstacle_points": obstacle_points,
        "additional_scissors_collision": False,
        "built_in_collision_kept_enabled": True,
        "sources": [],
    }
    write_json(session / "session.json", state)
    publish_latest_plan(session)
    print(f"\n四个腕滚法兰目标已写入本次会话：{session_candidates}")
    if pre_camera_output.resolve() != session_candidates.resolve():
        print(f"显式配置的位姿输出：{pre_camera_output}")
    print("未连接机器人；没有运行IK、路径规划或运动。")


def execute_pair(args) -> None:
    """Move exactly one left/right view pair; never capture or fuse."""
    if not args.go or args.confirm != CONFIRM:
        raise SystemExit(
            f"拒绝移动：需要 --go --confirm {CONFIRM}")
    pair_number = int(args.pair)
    expected_state = "planned_not_moved" if pair_number == 1 \
        else "pair1_positioned"
    completed_state = f"pair{pair_number}_positioned"
    session = args.session.resolve()
    state_path = session / "session.json"
    state = read_json(state_path)
    if state.get("state") != expected_state:
        raise RuntimeError(
            f"pair {pair_number} requires state {expected_state}, "
            f"found {state.get('state')}")
    age = time.time() - float(state["created_unix"])
    if age > args.max_plan_age_min * 60:
        raise RuntimeError(
            f"计划已过 {age/60:.1f} 分钟，请重新 plan，防止植株已移动")
    plan_data = read_json(session / "view_plan.json")
    validate_plan(plan_data)
    labels = PAIR_LABELS[pair_number]
    require_matching_planner(state)
    state["state"] = f"moving_pair{pair_number}"
    state.setdefault("pair_motion", {})[str(pair_number)] = []
    write_json(state_path, state)
    try:
        print(f"[pair {pair_number}] 使用PLAN缓存路径；不重新计算2mm路径", flush=True)
        print(f"[pair {pair_number}] 左右臂非阻塞指令连续发送并同步监测", flush=True)
        moved = move_cached_pair(session, pair_number)
        state["pair_motion"][str(pair_number)].append({
            "views": list(labels), "cached_simultaneous_motion": moved,
        })
        write_json(state_path, state)
        state["state"] = completed_state
        state[f"pair{pair_number}_completed_unix"] = time.time()
        write_json(state_path, state)
    except BaseException as exc:
        state["state"] = f"failed_during_pair{pair_number}_hold"
        state["failure"] = f"{type(exc).__name__}: {exc}"
        write_json(state_path, state)
        raise

    print(f"\n第 {pair_number} 组到位；程序现在结束，不拍照、不融合、不返回。")
    if pair_number == 1:
        print("请按原命令分别拍 left_front 和 right_front；"
              "确认完成后再执行 pair 2。")
    else:
        print("请按原命令分别拍 left_side 和 right_side；"
              "然后仍用原 fuse 命令融合。")


def execute_one_view(args) -> None:
    """Move exactly one reviewed view, enforcing the four-view sequence."""
    if not args.go or args.confirm != CONFIRM:
        raise SystemExit(f"拒绝移动：需要 --go --confirm {CONFIRM}")
    session = args.session.resolve()
    state_path = session / "session.json"
    state = read_json(state_path)
    completed = list(state.get("manually_positioned_views", []))
    expected_index = len(completed)
    if expected_index >= len(EXPECTED_ORDER):
        raise RuntimeError("all four views are already positioned")
    expected = EXPECTED_ORDER[expected_index]
    if args.view != expected:
        raise RuntimeError(
            f"next single view must be {expected}, not {args.view}")
    age = time.time() - float(state["created_unix"])
    if age > args.max_plan_age_min * 60:
        raise RuntimeError(
            f"计划已过 {age/60:.1f} 分钟，请重新 plan，防止植株已移动")
    plan_data = read_json(session / "view_plan.json")
    validate_plan(plan_data)
    rows = {row["view"]: row for row in plan_data["views"]}
    row = rows[args.view]
    require_matching_planner(state)
    print(f"[{args.view}] 从实时 q19 重做2 mm和相机链预检", flush=True)
    dry = move_target(
        row["side"], row["target_base_flange_xyz_wxyz"], go=False,
        plant_target=state["target_base_xyz"],
        expected_camera=row["camera_xyz"])
    print(f"[{args.view}] 低速移动 {row['side']} 臂", flush=True)
    moved = move_target(
        row["side"], row["target_base_flange_xyz_wxyz"], go=True,
        plant_target=state["target_base_xyz"],
        expected_camera=row["camera_xyz"])
    completed.append(args.view)
    state["manually_positioned_views"] = completed
    state["state"] = "single_view_positioning"
    state.setdefault("single_view_motion", []).append({
        "view": args.view, "dry_run": dry, "motion": moved})
    write_json(state_path, state)
    print(f"\n{args.view} 已到位并通过真实法兰/相机位置及朝向复核。")
    print("程序已结束；请先从网页确认画面，再执行下一个单视角命令。")


def execute_staged(args) -> None:
    """Move both pairs with one persistent X86 RobotLib process."""
    if not args.go or args.confirm != CONFIRM:
        raise SystemExit(f"拒绝移动：需要 --go --confirm {CONFIRM}")
    session = args.session.resolve()
    state_path = session / "session.json"
    state = read_json(state_path)
    if state.get("state") != "planned_not_moved":
        raise RuntimeError(
            "staged motion requires state planned_not_moved, found "
            f"{state.get('state')}")
    age = time.time() - float(state["created_unix"])
    if age > args.max_plan_age_min * 60:
        raise RuntimeError(
            f"计划已过 {age/60:.1f} 分钟，请重新 plan，防止植株已移动")
    validate_plan(read_json(session / "view_plan.json"))
    require_matching_planner(state)
    state["state"] = "moving_pair1_persistent_stage"
    state["persistent_stage"] = {
        "one_x86_process": True,
        "one_robotlib_connection": True,
        "prepare_arms_once": True,
    }
    write_json(state_path, state)
    try:
        report = move_cached_stage(session, state_path, state)
        state["persistent_stage"]["motion"] = report
        state["state"] = "pair2_positioned"
        state["pair2_completed_unix"] = time.time()
        write_json(state_path, state)
    except BaseException as exc:
        # If pair 1 reached its reviewed endpoint, preserve that recoverable
        # state so the operator may inspect/capture it or run pair 2 later.
        current = read_json(state_path)
        if current.get("state") not in ("pair1_positioned", "moving_pair2"):
            current["state"] = "failed_during_pair1_hold"
        elif current.get("state") == "moving_pair2":
            current["state"] = "failed_during_pair2_hold"
        current["failure"] = f"{type(exc).__name__}: {exc}"
        write_json(state_path, current)
        raise
    print("\n第二组已到位；程序结束，不拍照、不融合、不返回。")


def main() -> None:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="command", required=True)
    p = sub.add_parser(
        "plan", help="head locate + export four calibrated flange targets")
    p.add_argument("--aim", default=DEFAULT_AIM)
    p.add_argument("--out-root", type=Path,
                   default=HERE / "auto_four_view_2mm_runs")
    p.add_argument("--frame-head", action="store_true")
    p.add_argument("--head-confirm", default="")
    rp = sub.add_parser(
        "replan-existing",
        help="reuse head localisation and export flange targets; no RobotLib")
    rp.add_argument("session", type=Path)
    rp.add_argument("--aim", default=DEFAULT_AIM)
    e = sub.add_parser(
        "pair", help="move exactly one left/right pair; no capture/fuse")
    e.add_argument("session", type=Path)
    e.add_argument("pair", type=int, choices=(1, 2))
    e.add_argument("--go", action="store_true")
    e.add_argument("--confirm", default="")
    e.add_argument("--max-plan-age-min", type=float, default=45.0)
    one = sub.add_parser(
        "one", help="move exactly one reviewed view and stop")
    one.add_argument("session", type=Path)
    one.add_argument("view", choices=EXPECTED_ORDER)
    one.add_argument("--go", action="store_true")
    one.add_argument("--confirm", default="")
    one.add_argument("--max-plan-age-min", type=float, default=45.0)
    s = sub.add_parser(
        "staged", help="pair 1, wait for Enter, pair 2; never capture/fuse")
    s.add_argument("session", type=Path)
    s.add_argument("--go", action="store_true")
    s.add_argument("--confirm", default="")
    s.add_argument("--max-plan-age-min", type=float, default=45.0)
    args = ap.parse_args()
    if args.command == "plan":
        plan(args)
    elif args.command == "replan-existing":
        replan_existing(args)
    elif args.command == "one":
        execute_one_view(args)
    elif args.command == "staged":
        execute_staged(args)
    else:
        execute_pair(args)


if __name__ == "__main__":
    main()
