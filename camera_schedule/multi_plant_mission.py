#!/usr/bin/env python3
"""Far discovery and mission bookkeeping for consecutive tomato plants.

Discovery may move only the head.  It never enables either arm or the chassis.
The resulting X86 navigation plan is consumed by ``multi_plant_nav_remote.py``.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import time
import sys

# Offline row commands must not import GPU perception or remote robot helpers.
if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'row':
    from row_plant_mission import main as row_main
    row_main(sys.argv[2:])
    raise SystemExit(0)

import cv2
import numpy as np

import auto_dual_arm_four_view_2mm as four
import auto_left_native_three_view as old
from ffs_rgb_cutout import ROOT, detector_results
import three_view_fast as three


HERE = Path(__file__).resolve().parent
RUNS = HERE / "multi_plant_runs"
LATEST = RUNS / "LATEST"
REGISTRY = RUNS / "mission_registry.json"
REMOTE = "/home/corenetic/pruning_runtime"
HEAD_CONFIRM = "SCAN_HEAD_FOR_MULTI_PLANT"
DONE_CONFIRM = "MARK_SELECTED_PLANT_DONE"
MOVE_CONFIRM = "MOVE_BASE_TO_SELECTED_PLANT"
VISUAL_STEP_CONFIRM = "MOVE_BASE_VISUAL_ODOM_STEP"
FX_FRACTION = 0.538712
FY_FRACTION = 0.958248
CY_FRACTION = 0.50613
HEAD_PITCH_LIMIT = (-0.31416, 0.523599)
HEAD_YAW_LIMIT = (-1.53589, 1.53589)


def write_json(path: Path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name + ".tmp")
    temp.write_text(json.dumps(value, indent=2, ensure_ascii=False),
                    encoding="utf-8")
    os.replace(temp, path)


def read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def load_detector(path: Path):
    """Load only YOLO for far discovery; MobileSAM is not used here."""
    from ultralytics import YOLOWorld
    if not path.is_file():
        raise FileNotFoundError(f"missing detector weights: {path}")
    return YOLOWorld(str(path))


def wrapped_json(result):
    output = (result.stdout or "") + "\n" + (result.stderr or "")
    if "JSONSTART" not in output or "JSONEND" not in output:
        raise RuntimeError("remote helper returned no JSON: " + output[-1800:])
    return json.loads(output.split("JSONSTART", 1)[1].split("JSONEND", 1)[0])


def remote_nav(arguments, timeout=180.0):
    command = (f"cd {shlex.quote(REMOTE)} && timeout {int(timeout)} "
               "python3 multi_plant_nav_remote.py "
               + " ".join(shlex.quote(str(v)) for v in arguments))
    result = old.robot_command(command, timeout=timeout + 30, check=False)
    report = wrapped_json(result)
    if result.returncode:
        raise RuntimeError("remote navigation helper failed: "
                           + ((result.stderr or result.stdout)[-1800:]))
    return report


def remote_visual_step(target, standoff, max_travel, go=False, timeout=90.0):
    arguments = [
        *[f"{float(v):.9f}" for v in target],
        "--standoff", f"{float(standoff):.3f}",
        "--max-travel", f"{float(max_travel):.3f}",
    ]
    if go:
        arguments += ["--go", "--confirm", VISUAL_STEP_CONFIRM]
    helper = "visual_base_step_remote.py"
    if os.environ.get("AGX_LAB_TRAVEL") == "1":
        helper = "lab_visual_base_step_remote.py"
        arguments.append("--agx-travel")
    command = (f"cd {shlex.quote(REMOTE)} && timeout {int(timeout)} "
               f"python3 {helper} "
               + " ".join(shlex.quote(str(v)) for v in arguments))
    result = old.robot_command(command, timeout=timeout + 30, check=False)
    report = wrapped_json(result)
    if result.returncode:
        raise RuntimeError("remote visual base helper failed: "
                           + ((result.stderr or result.stdout)[-1800:]))
    return report


def upload_helpers():
    subprocess.run([
        "/usr/bin/python3", str(HERE / "robot_ftp.py"),
        "put", str(HERE / "multi_plant_nav_remote.py"),
        REMOTE + "/multi_plant_nav_remote.py",
        "put", str(HERE / "multi_plant_nav_probe_remote.py"),
        REMOTE + "/multi_plant_nav_probe_remote.py",
        "put", str(HERE / "multi_plant_stow_remote.py"),
        REMOTE + "/multi_plant_stow_remote.py",
        "put", str(HERE / "visual_base_step_remote.py"),
        REMOTE + "/visual_base_step_remote.py",
        "put", str(HERE / "head_frame_remote.py"),
        REMOTE + "/head_frame_remote.py",
    ], check=True, timeout=180)


def detections(image, detector):
    result = detector_results(detector, image, "0")
    h, w = image.shape[:2]
    rows = []
    if result.boxes is None:
        return rows
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    green = ((hsv[..., 0] >= 25) & (hsv[..., 0] <= 105)
             & (hsv[..., 1] >= 18))
    for xyxy, conf, cls in zip(result.boxes.xyxy.cpu().numpy(),
                               result.boxes.conf.cpu().numpy(),
                               result.boxes.cls.cpu().numpy()):
        if result.names[int(cls)] != "potted plant":
            continue
        x0, y0, x1, y1 = [int(round(float(v))) for v in xyxy]
        x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
        if x1 <= x0 or y1 <= y0:
            continue
        area = (x1-x0)*(y1-y0)/float(w*h)
        if not 0.0010 <= area <= 0.80:
            continue
        gf = float(green[y0:y1, x0:x1].mean())
        if gf < 0.018:
            continue
        u = .5*(x0+x1)
        v = .5*(y0+y1)
        right = math.atan2(u-.5*w, FX_FRACTION*w)
        down = math.atan2(v-CY_FRACTION*h, FY_FRACTION*h)
        rows.append({
            "box_xyxy": [x0, y0, x1, y1],
            "confidence": float(conf), "area_fraction": area,
            "green_fraction": gf, "pixel_right_rad": right,
            "pixel_down_rad": down, "pixel_center": [u, v],
        })
    return rows


def scan_head(aim, session, detector):
    scan_dir = session / "far_scan"
    scan_dir.mkdir(parents=True)
    status = four.remote_head_json(["status"])
    current_pitch, current_yaw = [
        float(v) for v in status["head_before_pitch_yaw_rad"]]

    def inspect(pitch, yaw, label, move):
        if move:
            four.remote_head_json([
                "move", f"{pitch:.8f}", f"{yaw:.8f}", "--go", "--confirm",
                four.HEAD_CONFIRM,
            ])
            time.sleep(.7)
        image_path = scan_dir / f"scan_{label}_p{pitch:+.2f}_y{yaw:+.2f}.jpg"
        image = four.fetch_head_preview(aim, image_path)
        found = detections(image, detector)
        if os.environ.get("AGX_LAB_FRONT_PLANT") == "1":
            # Project the chassis forward bearing into the current head image.
            width = image.shape[1]
            forward_x = width * (0.5 + FX_FRACTION * math.tan(yaw))
            found = [row for row in found
                     if row["box_xyxy"][0] <= forward_x <= row["box_xyxy"][2]]
        for candidate in found:
            candidate.update({"head_pitch_rad": pitch, "head_yaw_rad": yaw,
                              "image": str(image_path)})
            candidate["bearing_base_rad"] = yaw - candidate["pixel_right_rad"]
            candidate["score"] = (candidate["confidence"]
                                  + 2.0*candidate["area_fraction"]
                                  - .18*abs(candidate["pixel_right_rad"])
                                  - .10*abs(candidate["pixel_down_rad"]))
        return found

    # Fast path: inspect exactly what the head currently sees.  A visible
    # front plant must not trigger a slow blind sweep.
    rows = inspect(current_pitch, current_yaw, "00_current", move=False)
    if rows:
        return rows

    # Recovery only: first look straight ahead, then widen yaw and pitch.
    # Positive Monte02 pitch looks down, so -0.10 is the upward fallback.
    search = (
        (0.18, 0.00),
        (0.18, 0.48), (0.18, -0.48),
        (-0.10, 0.00), (0.42, 0.00),
        (-0.10, 0.48), (-0.10, -0.48),
        (0.42, 0.48), (0.42, -0.48),
        (0.18, 0.92), (0.18, -0.92),
    )
    for index, (pitch, yaw) in enumerate(search, 1):
        if max(abs(pitch-current_pitch), abs(yaw-current_yaw)) < .02:
            continue
        rows = inspect(pitch, yaw, f"{index:02d}_fallback", move=True)
        if rows:
            return rows
    return []


def choose_candidate(rows, registry):
    excluded = [float(v) for v in registry.get("processed_bearings_hint_rad", [])]
    usable = []
    for row in rows:
        separation = min((abs(math.atan2(math.sin(row["bearing_base_rad"]-old),
                                         math.cos(row["bearing_base_rad"]-old)))
                          for old in excluded), default=99.0)
        row["processed_bearing_separation_deg"] = math.degrees(separation)
        if separation >= math.radians(5.0):
            usable.append(row)
    if not usable:
        raise RuntimeError("scan found plants, but all match the processed-target exclusion")
    return max(usable, key=lambda row: row["score"])


def processed_bearings(registry, navigation_location):
    if (not isinstance(navigation_location, list) or len(navigation_location) < 3
            or not navigation_location[0] or not navigation_location[2]):
        return []
    pose = navigation_location[1]
    mx, my = float(pose[0]), float(pose[1])
    qw, qz = float(pose[3]), float(pose[6])
    yaw = math.atan2(2*qw*qz, 1-2*qz*qz)
    bearings = []
    for row in registry.get("processed", []):
        tx, ty = [float(v) for v in row["target_map_xy"]]
        distance = math.hypot(tx-mx, ty-my)
        # Only suppress a previously processed plant that is still close
        # enough to be a plausible detection in the new scan.
        if distance <= 4.5:
            bearings.append(math.atan2(ty-my, tx-mx)-yaw)
    return bearings


def centre_selected(aim, session, selected, detector):
    # Correct both axes from the selected box centre.  Positive pitch looks
    # down; positive yaw looks left, hence the signs below.
    pitch = max(HEAD_PITCH_LIMIT[0] + .01,
                min(HEAD_PITCH_LIMIT[1] - .01,
                    float(selected["head_pitch_rad"])
                    + float(selected.get("pixel_down_rad", 0.0))))
    yaw = max(HEAD_YAW_LIMIT[0] + .03,
              min(HEAD_YAW_LIMIT[1] - .03,
                  float(selected["head_yaw_rad"])
                  - float(selected["pixel_right_rad"])))
    four.remote_head_json([
        "move", f"{pitch:.8f}", f"{yaw:.8f}", "--go", "--confirm",
        four.HEAD_CONFIRM,
    ])
    time.sleep(.8)
    image_path = session / "selected_centred_preview.jpg"
    image = four.fetch_head_preview(aim, image_path)
    rows = detections(image, detector)
    if not rows:
        raise RuntimeError("selected plant disappeared after head centring")
    centre = min(rows, key=lambda row: abs(row["pixel_right_rad"]))
    if abs(centre["pixel_right_rad"]) > math.radians(12):
        raise RuntimeError("selected plant is still too far off-axis after centring")
    save_selected_box(session, image, centre)
    return centre


def save_selected_box(session, image, detection):
    overlay = image.copy()
    box = detection["box_xyxy"]
    cv2.rectangle(overlay, tuple(box[:2]), tuple(box[2:]), (0, 230, 255), 3)
    cv2.putText(overlay, f"selected {detection['confidence']:.3f}", (box[0], max(24, box[1]-8)),
                cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 230, 255), 2)
    cv2.imwrite(str(session / "selected_centred_bbox.jpg"), overlay)


def robust_far_target(capture: Path, detector, expected=None, front_only=False):
    xyz = np.load(capture / "model" / "xyz.npy", mmap_mode="r")
    image = cv2.imread(str(capture / "rgb_original.png"), cv2.IMREAD_COLOR)
    if image is None or xyz.shape[:2] != image.shape[:2]:
        raise RuntimeError("invalid far head capture")
    rows = detections(image, detector)
    if not rows:
        raise RuntimeError("formal FFS capture contains no potted plant")
    if expected is None and not front_only:
        return far_target_from_box(capture, image, xyz, min(rows, key=lambda row: abs(row["pixel_right_rad"])))
    candidates = []
    for row in rows:
        try:
            candidates.append(far_target_from_box(capture, image, xyz, row, min_depth=.35))
        except RuntimeError:
            continue
    if front_only:
        candidates = [candidate for candidate in candidates
                      if abs(math.atan2(candidate["target_base_xyz"][1],
                                        candidate["target_base_xyz"][0])) <= math.radians(10)]
        if not candidates:
            raise RuntimeError("正前方 ±10° 内没有有效深度的盆栽，停止接近。")
        return min(candidates, key=lambda candidate: math.hypot(*candidate["target_base_xyz"][:2]))

    def distance(candidate):
        return math.dist(candidate["target_base_xyz"][:2], expected[:2])
    if not candidates:
        raise RuntimeError("no potted plant has usable depth near the odometry target")
    target = min(candidates, key=distance)
    if distance(target) > .22:
        raise RuntimeError(f"could not reidentify the original plant: nearest detection differs by {distance(target):.2f}m")
    return target


def far_target_from_box(capture, image, xyz, row, min_depth=.55):
    x0, y0, x1, y1 = row["box_xyxy"]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    green = ((hsv[..., 0] >= 25) & (hsv[..., 0] <= 105)
             & (hsv[..., 1] >= 18))
    region = np.zeros(green.shape, bool)
    region[max(0, int(y0+.12*(y1-y0))):min(region.shape[0], int(y0+.90*(y1-y0))),
           max(0, int(x0+.10*(x1-x0))):min(region.shape[1], int(x0+.90*(x1-x0)))] = True
    valid = (region & green & np.isfinite(xyz).all(axis=2)
             & (xyz[..., 2] >= min_depth) & (xyz[..., 2] <= 4.5))
    z = np.asarray(xyz[..., 2][valid], float)
    if len(z) < 80:
        raise RuntimeError(f"far FFS has only {len(z)} valid green plant depths")
    bins = np.arange(min_depth - .05, 4.56, .05)
    hist, edges = np.histogram(z, bins=bins)
    peak = int(np.argmax(hist))
    centre_z = .5*(edges[peak]+edges[peak+1])
    cluster = valid & (np.abs(xyz[..., 2]-centre_z) <= .12)
    points = np.asarray(xyz[cluster], np.float64)
    if len(points) < 60:
        raise RuntimeError("far FFS dominant-depth cluster is too sparse")
    pcam = np.median(points, axis=0)
    spread = np.quantile(points[:, 2], .9)-np.quantile(points[:, 2], .1)
    if spread > .30:
        raise RuntimeError(f"far FFS depth cluster is too broad: {spread:.3f}m")
    api_pose = capture / "api_pose.json"
    if api_pose.is_file():
        snap = read_json(api_pose)
        pose = snap["pose_base_camera_xyz_wxyz"]
    else:
        meta = read_json(capture / "meta.json")
        after = meta.get("robot_pose", {}).get("after") or {}
        pose = after.get("tf")
        if pose is None:
            raise RuntimeError("far capture has no calibrated RobotLib head pose")
    transform = three.pose_T(pose)
    pbase = transform[:3, :3] @ pcam + transform[:3, 3]
    return {
        "strategy": "far YOLO box + green dominant FFS depth; navigation only",
        "box_xyxy": row["box_xyxy"],
        "confidence": row["confidence"],
        "depth_support": int(len(points)),
        "depth_q10_q90_m": [float(np.quantile(points[:, 2], .1)),
                             float(np.quantile(points[:, 2], .9))],
        "target_camera_xyz": pcam.tolist(),
        "target_base_xyz": pbase.tolist(),
        "warning": "not reused for wrist views; close-range head localization is mandatory",
    }


def acquire_visual_target(aim, work: Path, detector, expected=None):
    """Head scan, centre one plant, then obtain a calibrated FFS target."""
    work.mkdir(parents=True, exist_ok=True)
    front_only = expected is None and os.environ.get("AGX_LAB_TRAVEL") == "1"
    if front_only:
        pitch, yaw = four.remote_head_json(["status"])["head_before_pitch_yaw_rad"]
        if abs(yaw) > math.radians(3):
            four.remote_head_json(["move", f"{pitch:.8f}", "0", "--go", "--confirm", four.HEAD_CONFIRM])
    elif expected is None:
        candidates = scan_head(aim, work, detector)
        if not candidates:
            raise RuntimeError("head scan found no potted plant")
        if os.environ.get("AGX_LAB_FRONT_PLANT") == "1":
            selected = min(candidates, key=lambda row: (abs(row["bearing_base_rad"]), -row["score"]))
        else:
            selected = max(candidates, key=lambda row: row["score"])
        centred = centre_selected(aim, work, selected, detector)
        write_json(work / "scan.json", {
            "candidates": candidates, "selected": selected, "centred": centred,
        })
    started = time.monotonic()
    remote_capture = old.shoot_remote(aim, "head")
    captured = time.monotonic()
    local_capture = work / "head_capture"
    old.pull_capture(remote_capture["out"], local_capture,
                     work.name + "_head", minimal=False, aim=aim)
    pulled = time.monotonic()
    target = robust_far_target(local_capture, detector, expected, front_only=front_only)
    if front_only:
        save_selected_box(work, cv2.imread(str(local_capture / "rgb_original.png")), target)
    print(f"[HEAD_TARGET_TIMING] {work.name}: capture={captured-started:.2f}s "
          f"transfer={pulled-captured:.2f}s inference={time.monotonic()-pulled:.2f}s", flush=True)
    write_json(work / "target.json", target)
    return target


def publish_latest(session):
    temp = RUNS / ".LATEST.tmp"
    temp.unlink(missing_ok=True)
    temp.symlink_to(session.name)
    os.replace(temp, LATEST)


def discover(args):
    if args.confirm != HEAD_CONFIRM:
        raise SystemExit(f"required: --confirm {HEAD_CONFIRM}")
    RUNS.mkdir(parents=True, exist_ok=True)
    session = RUNS / time.strftime("%Y%m%d_%H%M%S")
    session.mkdir()
    detector = load_detector(ROOT / "yolov8s-world.pt")
    print("远距离头部FFS粗定位（无地图）。", flush=True)
    target = acquire_visual_target(args.aim, session / "coarse_0", detector)
    preview = remote_visual_step(
        target["target_base_xyz"], standoff=.90, max_travel=1.25, go=False)
    write_json(session / "far_target.json", target)
    write_json(session / "visual_step_preview.json", preview)
    state = {
        "state": "visual_planned_not_moved", "created_unix": time.time(),
        "target_base_xyz": target["target_base_xyz"],
        "standoff_m": args.standoff,
        "requires_close_relocalization": True,
    }
    write_json(session / "session.json", state)
    publish_latest(session)
    print(f"MULTI_PLANT_SESSION={session}")
    print(f"远目标距离 {preview['target_range_m']:.2f}m；"
          "实验室目标距离为0.41m，较远时先到0.90m并复测。")
    print("本步骤只移动头部并拍照，底盘和双臂未动。")


def mark_done(args):
    if args.confirm != DONE_CONFIRM:
        raise SystemExit(f"required: --confirm {DONE_CONFIRM}")
    session = args.session.resolve()
    state = read_json(session / "session.json")
    if "target_map_xy" not in state:
        raise RuntimeError(
            "legacy mapless session has no persistent plant position; cannot safely mark it done. "
            "The table-row ID/registry prototype is available via multi-plant-row (offline only).")
    registry = read_json(REGISTRY) if REGISTRY.is_file() else {"processed": []}
    target = [float(v) for v in state["target_map_xy"]]
    if not any(math.hypot(target[0]-row["target_map_xy"][0],
                          target[1]-row["target_map_xy"][1]) < .20
               for row in registry["processed"]):
        registry["processed"].append({
            "target_map_xy": target, "session": str(session),
            "completed_unix": time.time(),
        })
    # A fresh discover recomputes current bearings from map targets; do not
    # persist image-space hints across a chassis move.
    registry["processed_bearings_hint_rad"] = []
    write_json(REGISTRY, registry)
    state["state"] = "plant_marked_done"
    state["completed_unix"] = time.time()
    write_json(session / "session.json", state)
    print(f"已登记完成植株：map_xy={target}；下一轮不会把旧会话当新目标。")


def target_after_step(step):
    def rotation(pose):
        yaw = 2 * math.atan2(pose[6], pose[3])
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s], [s, c]])
    before, after = step["odom_before"], step["odom_after"]
    target = step["target_base_xyz"]
    world = rotation(before) @ target[:2] + before[:2]
    xy = rotation(after).T @ (world - after[:2])
    return [*xy.tolist(), target[2]]


def aim_head_yaw(yaw, minimum_pitch=None):
    pitch, current_yaw = four.remote_head_json(["status"])["head_before_pitch_yaw_rad"]
    target_pitch = max(pitch, minimum_pitch) if minimum_pitch is not None else pitch
    if max(abs(yaw - current_yaw), abs(target_pitch - pitch)) > math.radians(3):
        four.remote_head_json(["move", f"{target_pitch:.8f}", f"{yaw:.8f}",
                               "--go", "--confirm", four.HEAD_CONFIRM])


def approach(args):
    if args.confirm != MOVE_CONFIRM:
        raise SystemExit(f"required: --confirm {MOVE_CONFIRM}")
    session = args.session.resolve()
    state_path = session / "session.json"
    state = read_json(state_path)
    phase = state.get("state")
    resumable = {
        "visual_planned_not_moved",
        "coarse_step_complete_requires_refine",
        "refined_target_ready",
        "fine_step_complete_requires_verify",
    }
    if phase not in resumable:
        raise RuntimeError(
            f"approach cannot safely resume from state {phase!r}; rediscover")
    initial = [float(v) for v in state["target_base_xyz"]]
    initial_range = float(state.get(
        "coarse_range_before_m", math.hypot(initial[0], initial[1])))
    lab_travel = os.environ.get("AGX_LAB_TRAVEL") == "1"
    if phase == "visual_planned_not_moved":
        state["state"] = "coarse_step_in_progress"
        write_json(state_path, state)
        single = lab_travel and initial_range <= .90
        first = remote_visual_step(initial, standoff=.41 if single else .90, max_travel=1.25,
                                   go=True, timeout=120)
        write_json(session / "visual_step_1.json", first)
        if single:
            write_json(session / "visual_step_2.json", first)
            state["refined_range_m"] = initial_range
        state["state"] = ("fine_step_complete_requires_verify" if single else
                          "coarse_step_complete_requires_refine")
        state["coarse_range_before_m"] = initial_range
        write_json(state_path, state)
        phase = state["state"]
    else:
        first = read_json(session / "visual_step_1.json")

    detector = load_detector(ROOT / "yolov8s-world.pt")
    if phase == "coarse_step_complete_requires_refine":
        print("第一段已抱闸，重新头部FFS定位。", flush=True)
        expected = target_after_step(first) if lab_travel else None
        if expected is not None:
            aim_head_yaw(math.atan2(expected[1], expected[0]))
        refined = acquire_visual_target(args.aim, session / "refine_1", detector, expected)
        refined_xyz = [float(v) for v in refined["target_base_xyz"]]
        refined_range = math.hypot(refined_xyz[0], refined_xyz[1])
        if (first["travelled_odom_m"] >= .08
                and refined_range >= initial_range - .04):
            raise RuntimeError(
                f"visual range did not decrease after first step: "
                f"{initial_range:.3f} -> {refined_range:.3f}m")
        state.update({"state": "refined_target_ready",
                      "refined_target_base_xyz": refined_xyz,
                      "refined_range_m": refined_range})
        write_json(state_path, state)
        phase = state["state"]
    else:
        refined_range = float(state["refined_range_m"])
        if phase == "refined_target_ready":
            refined_xyz = [float(v) for v in state["refined_target_base_xyz"]]

    if phase == "refined_target_ready":
        state["state"] = "fine_step_in_progress"
        write_json(state_path, state)
        second = remote_visual_step(refined_xyz, standoff=.41 if lab_travel else .55, max_travel=.65,
                                    go=True, timeout=90)
        write_json(session / "visual_step_2.json", second)
        state["state"] = "fine_step_complete_requires_verify"
        write_json(state_path, state)

    print("第二段已抱闸，验证最终视觉距离。", flush=True)
    last = read_json(session / "visual_step_2.json")
    verify_dir = session / "verify_2"
    if (verify_dir / "head_capture").exists():
        verify_dir = session / f"verify_2_retry_{time.time_ns()}"
    expected = target_after_step(last) if lab_travel else None
    if expected is not None:
        aim_head_yaw(0.0, minimum_pitch=math.radians(23))
    final_target = acquire_visual_target(args.aim, verify_dir, detector, expected)
    final_xyz = [float(v) for v in final_target["target_base_xyz"]]
    final_range = math.hypot(final_xyz[0], final_xyz[1])
    low, high = (.38, .55) if lab_travel else (.42, .72)
    if not low <= final_range <= high:
        raise RuntimeError(
            f"final visual range outside [{low:.2f},{high:.2f}]m: {final_range:.3f}m")
    state["state"] = "base_arrived_requires_close_relocalization"
    state["base_arrived_unix"] = time.time()
    state["coarse_range_before_m"] = initial_range
    state["refined_range_m"] = refined_range
    state["final_verified_range_m"] = final_range
    state["verified_head_dir"] = str(verify_dir.resolve())
    write_json(state_path, state)
    print(f"无地图视觉闭环到位：{initial_range:.2f} -> "
          f"{refined_range:.2f} -> {final_range:.2f}m。")


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    discover_p = sub.add_parser("discover")
    discover_p.add_argument("--aim", default="http://192.168.23.204:8796")
    discover_p.add_argument("--standoff", type=float, default=.50)
    discover_p.add_argument("--confirm", default="")
    done = sub.add_parser("done")
    done.add_argument("session", type=Path)
    done.add_argument("--confirm", default="")
    move = sub.add_parser("approach")
    move.add_argument("session", type=Path)
    move.add_argument("--aim", default="http://192.168.23.204:8796")
    move.add_argument("--confirm", default="")
    args = parser.parse_args()
    if args.command == "discover":
        discover(args)
    elif args.command == "done":
        mark_done(args)
    else:
        approach(args)


if __name__ == "__main__":
    main()
