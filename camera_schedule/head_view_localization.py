#!/usr/bin/env python3
"""Fast active three-view capture for the tomato side-shoot project.

The script is a companion to ``aim_fast.py`` (port 8795).  It does not import
or call the old slow ``aim.py``/``aim_coral_api.py`` path.

Safe/read-only commands::

    # Existing fast output: check the plant locator in camera coordinates.
    /usr/bin/python3 three_view_fast.py --offline aim_run/173545/fast_left --cam left

    # Shoot the head, locate the plant in robot-base coordinates, and ask the
    # calibrated RobotLib API for two left-wrist IK candidates.  No arm moves.
    /usr/bin/python3 three_view_fast.py --locate

    # Capture the head and stationary left wrist, then fuse them.  The right
    # wrist is excluded by default because it carries scissors.
    /usr/bin/python3 three_view_fast.py --capture-current

    # Explicitly include the stationary right camera (still no arm movement).
    /usr/bin/python3 three_view_fast.py --capture-current --cams left,right

Every capture gets a RobotLib ``base -> camera`` snapshot.  ROS is used only by
the AGX camera/FFS transport inside aim_fast; ROS TF and the factory URDF are
never used for hand-eye placement or fusion.

This version deliberately has no ``--go``.  RobotLib IK does not collision
check and the current local checker does not contain the scissors geometry.
The generated plan must be reviewed before a separate movement command is
enabled.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import time
import urllib.parse
import urllib.request

import cv2
import numpy as np

from timing_debug import StageTimer, write_report
from plant_instance_guard import HEAD_LOCALIZATION_REVISION


HERE = Path(__file__).resolve().parent
DEFAULT_AIM = os.environ.get("AIM_FAST_URL", "http://127.0.0.1:8795")
FRAMES = {"left": "link_lt_sensor_rgbd",
          "right": "link_rt_sensor_rgbd",
          "head": "link_h_sensor_rgbd"}
TINT = {"head": np.array([90, 190, 255], np.uint8),
        "left": np.array([255, 170, 70], np.uint8),
        "right": np.array([100, 255, 130], np.uint8)}


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, obj) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False,
                               default=lambda x: x.tolist()
                               if isinstance(x, np.ndarray) else str(x)),
                    encoding="utf-8")


def quat_R(w, x, y, z):
    q = np.asarray([w, x, y, z], float)
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def pose_T(pose) -> np.ndarray:
    pose = np.asarray(pose, float)
    if pose.shape != (7,):
        raise ValueError(f"API pose should be xyz+wxyz, got {pose.shape}")
    T = np.eye(4)
    T[:3, :3] = quat_R(*pose[3:])
    T[:3, 3] = pose[:3]
    return T


def depth_inputs(fast: Path, meta: dict, image_shape):
    """Load the 2-D depth image/mask used by view planning, never a PLY."""
    depth_path = fast / "depth.npz"
    if not depth_path.is_file():
        raise RuntimeError("head capture is missing required 2-D depth.npz")
    with np.load(depth_path) as packed:
        if "depth_m" not in packed:
            raise RuntimeError(f"{depth_path} has no depth_m")
        depth = packed["depth_m"].astype(np.float32, copy=False)
    depth_source = "depth.npz/depth_m"
    if depth.shape != tuple(image_shape):
        raise RuntimeError(
            f"RGB/depth shape mismatch: {image_shape} versus {depth.shape}")

    service_path = fast / "service_mask.png"
    service = cv2.imread(str(service_path), cv2.IMREAD_GRAYSCALE)
    if service is None:
        raise RuntimeError("head capture is missing required service_mask.png")
    if service.shape != depth.shape:
        raise RuntimeError("service_mask.png shape does not match depth")
    service_source = "service_mask.png"

    info = meta.get("camera_info") or {}
    values = info.get("k")
    if isinstance(values, list) and len(values) == 9:
        K = {"fx": float(values[0]), "fy": float(values[4]),
             "cx": float(values[2]), "cy": float(values[5]),
             "width": int(info.get("width", depth.shape[1])),
             "height": int(info.get("height", depth.shape[0]))}
        intrinsics_source = "meta.camera_info.k"
    else:
        raise RuntimeError("capture metadata has no 2-D camera intrinsics")
    return depth, service > 0, K, depth_source, service_source, intrinsics_source


def ray_hull_outer_extent(points_xy: np.ndarray, centre_xy, direction):
    """Intersect a centre ray with the outer hull of a projected 2-D mask."""
    points = np.asarray(points_xy, np.float32).reshape(-1, 2)
    if len(points) < 3:
        raise RuntimeError("too few mask boundary samples")
    hull = cv2.convexHull(points).reshape(-1, 2).astype(np.float64)
    centre = np.asarray(centre_xy, np.float64)
    ray = np.asarray(direction, np.float64)
    intersections = []
    for index, start in enumerate(hull):
        edge = hull[(index + 1) % len(hull)] - start
        # centre + t*ray = start + s*edge
        matrix = np.column_stack((ray, -edge))
        if abs(float(np.linalg.det(matrix))) < 1e-10:
            continue
        t, s = np.linalg.solve(matrix, start - centre)
        if t >= 0.0 and -1e-7 <= s <= 1.0 + 1e-7:
            intersections.append(float(t))
    if not intersections:
        raise RuntimeError("camera ray does not intersect combined mask hull")
    return max(intersections), len(hull)


from head_ray_geometry import image_mask_ray_edge


def _box(value, mode="xyxy"):
    if value is None:
        return None
    a = np.asarray(value, float).ravel()
    if a.size != 4 or not np.isfinite(a).all():
        return None
    if mode == "xywh":
        a = np.array([a[0], a[1], a[0] + a[2], a[1] + a[3]])
    return [int(round(v)) for v in a]


def plant_mask_and_boxes(fast: Path, original: np.ndarray, meta: dict):
    cut = meta.get("cutout") or {}
    bbox = (_box(cut.get("plant_box_xyxy")) or
            _box(cut.get("plant_box")))
    pot = _box(cut.get("pot_anchor_xywh"), "xywh")
    plant_path = fast / "plant_white.png"
    if not plant_path.is_file():
        raise RuntimeError("plant_white.png is missing; enable aim_fast cutout for the head shot")
    plant = cv2.imread(str(plant_path), cv2.IMREAD_COLOR)
    if plant is None or plant.shape != original.shape:
        raise RuntimeError("plant_white.png has an unexpected shape")
    # Pixels retained by the cutout keep their original RGB.  Near-white plant
    # pixels are rare; close the tiny holes but never replace this by the YOLO
    # rectangle (the rectangle is only a prompt, not the final silhouette).
    mask = np.any(plant < 247, axis=2)
    explicit_mask = cv2.imread(str(fast / "plant_mask.png"), cv2.IMREAD_GRAYSCALE)
    if explicit_mask is not None:
        if explicit_mask.shape != mask.shape:
            raise RuntimeError("plant_mask.png has an unexpected shape")
        mask = explicit_mask > 0
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE,
                            np.ones((3, 3), np.uint8)).astype(bool)
    ys, xs = np.nonzero(mask)
    if xs.size < 500:
        raise RuntimeError(f"plant cutout contains only {xs.size} foreground pixels")
    if bbox is None:
        bbox = [int(xs.min()), int(ys.min()), int(xs.max()) + 1,
                int(ys.max()) + 1]
    h, w = mask.shape
    bbox = [max(0, bbox[0]), max(0, bbox[1]), min(w, bbox[2]), min(h, bbox[3])]
    if pot is None:
        # Older aim_fast metadata did not retain pot_anchor_xywh.  Re-run the
        # same cheap colour anchor used by ffs_rgb_cutout; this imports no YOLO
        # or SAM model and is much better than guessing the middle of a wide
        # canopy box.
        try:
            from ffs_rgb_cutout import pot_anchor
            pot = _box(pot_anchor(original), "xywh")
        except Exception:
            pot = None
    if pot is None:
        bw, bh = bbox[2] - bbox[0], bbox[3] - bbox[1]
        pot = [int(bbox[0] + .32*bw), int(bbox[1] + .68*bh),
               int(bbox[0] + .68*bw), bbox[3]]
    pot = [max(0, pot[0]), max(0, pot[1]), min(w, pot[2]), min(h, pot[3])]
    return mask, bbox, pot


def dominant_depth(values, bin_m=0.01):
    z = np.asarray(values, float)
    z = z[np.isfinite(z) & (z > 0.12) & (z < 1.40)]
    if z.size < 80:
        return None, 0
    lo, hi = math.floor(float(z.min()) / bin_m) * bin_m, float(z.max()) + bin_m
    hist, edges = np.histogram(z, bins=np.arange(lo, hi + bin_m, bin_m))
    i = int(np.argmax(hist))
    centre = .5 * (edges[i] + edges[i + 1])
    near = z[np.abs(z - centre) <= 0.025]
    return float(np.median(near)), int(near.size)


def _plant_instance_depth_mask(mask, service_mask, z, rgb, K, T):
    """Build a plant instance from semantic seeds and service depth.

    The old path selected service pixels inside one ``zpot +/- 8 cm`` slab.
    That is useful for rejecting background, but it truncates tall plants when
    the leaves span multiple depth layers.  This keeps the same semantic and
    service-mask inputs, then uses a base-frame voxel component and a small
    spatial recovery shell instead of a global depth slab.
    """
    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
    hue, sat, val = cv2.split(hsv)
    green = ((hue >= 25) & (hue <= 105) & (sat >= 24) & (val >= 20))
    finite = np.isfinite(z) & (z > .10) & (z < 5.0) & service_mask
    # Green is the reliable seed for choosing the target 3-D component, but
    # it must not be the final plant definition: pale/yellow and saturated
    # highlights are valid leaves.  The semantic mask is retained through the
    # depth-connected recovery stage below.
    seed = mask & green & finite
    vv, uu = np.nonzero(seed)
    if len(vv) < 500:
        raise RuntimeError("insufficient semantic plant-depth seeds")
    depth = z[vv, uu].astype(np.float64, copy=False)
    camera = np.column_stack(((uu - K["cx"]) / K["fx"] * depth,
                              (vv - K["cy"]) / K["fy"] * depth,
                              depth))
    base = camera @ T[:3, :3].T + T[:3, 3]
    # Use a 30 mm component for the semantic seed. This bridges leaf/stem
    # gaps while remaining much smaller than the old unbounded image growth.
    cell = .030
    keys = np.floor(base / cell).astype(np.int32)
    unique, inverse, counts = np.unique(
        keys, axis=0, return_inverse=True, return_counts=True)
    lookup = {tuple(key): i for i, key in enumerate(unique)}
    seen = np.zeros(len(unique), bool)
    best = []
    for first in range(len(unique)):
        if seen[first]:
            continue
        seen[first] = True
        stack, component = [first], []
        while stack:
            i = stack.pop()
            component.append(i)
            k = unique[i]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        if dx == dy == dz == 0:
                            continue
                        j = lookup.get((int(k[0] + dx), int(k[1] + dy),
                                        int(k[2] + dz)))
                        if j is not None and not seen[j]:
                            seen[j] = True
                            stack.append(j)
        if not best or counts[component].sum() > counts[best].sum():
            best = component
    selected_seed = np.isin(inverse, best)
    selected_base = base[selected_seed]
    selected_keys = np.floor(selected_base / .025).astype(np.int32)
    shells = {
        (int(k[0] + dx), int(k[1] + dy), int(k[2] + dz))
        for k in np.unique(selected_keys, axis=0)
        for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)
    }
    all_v, all_u = np.nonzero(finite)
    all_depth = z[all_v, all_u].astype(np.float64, copy=False)
    all_camera = np.column_stack(((all_u - K["cx"]) / K["fx"] * all_depth,
                                  (all_v - K["cy"]) / K["fy"] * all_depth,
                                  all_depth))
    all_base = all_camera @ T[:3, :3].T + T[:3, 3]
    all_keys = np.floor(all_base / .025).astype(np.int32)
    shell = np.fromiter((tuple(k) in shells for k in all_keys), bool,
                        count=len(all_keys))
    # Keep the semantic component and nearby pale stems, but reject neutral
    # bright surfaces (the recurring table/light artifact).
    all_hsv = hsv[all_v, all_u]
    plant_colour = ((all_hsv[:, 0] >= 20) & (all_hsv[:, 0] <= 110) &
                    (all_hsv[:, 1] >= 12) & (all_hsv[:, 2] < 245))
    # A semantic MobileSAM pixel inside the selected 3-D shell is allowed to
    # survive even when it is bright/low-saturation.  This keeps overexposed
    # white leaves that the old HSV gate deleted.  The shell and selected
    # green 3-D component still prevent a rectangular prompt/background from
    # becoming the plant.
    semantic_near = shell & mask[all_v, all_u]
    chosen = shell & (plant_colour | semantic_near)
    result = np.zeros(z.shape, bool)
    result[all_v[chosen], all_u[chosen]] = True
    return result, {
        "seed_pixels": int(len(vv)),
        "seed_component_pixels": int(selected_seed.sum()),
        "recovered_shell_pixels": int(result.sum() - selected_seed.sum()),
        "method": "MobileSAM/side-depth semantic seeds + service-mask 30mm base component + 25-50mm shell",
    }


def select_head_plant_box(bgr: np.ndarray, return_detection=False, target_box=None):
    """Select the main near-axis potted plant without assuming an upright pot.

    The crouched head image can be strongly rolled, so the older lower-centre
    terracotta anchor may belong to a neighbouring pot.  YOLO supplies the
    semantics; area and optical-centre proximity only disambiguate multiple
    potted-plant detections in the same frame.
    """
    from ffs_rgb_cutout import detector_results, load_models, ROOT

    detector, _sam = load_models(ROOT / "yolov8s-world.pt",
                                 ROOT / "mobile_sam.pt")
    result = detector_results(detector, bgr, "0")
    h, w = bgr.shape[:2]
    diag = math.hypot(w, h)
    rows = []
    if result.boxes is not None:
        for xyxy, conf, cls in zip(result.boxes.xyxy.cpu().numpy(),
                                   result.boxes.conf.cpu().numpy(),
                                   result.boxes.cls.cpu().numpy()):
            if result.names[int(cls)] != "potted plant":
                continue
            x0, y0, x1, y1 = [float(v) for v in xyxy]
            area_fraction = max(0.0, (x1 - x0) * (y1 - y0) / (w * h))
            if area_fraction < 0.04 or area_fraction > 0.70:
                continue
            centre_distance = math.hypot(.5 * (x0 + x1) - .5 * w,
                                         .5 * (y0 + y1) - .5 * h) / diag
            score = float(conf) + 1.35 * area_fraction - 0.55 * centre_distance
            rows.append({
                "box": [max(0, int(round(x0))), max(0, int(round(y0))),
                        min(w, int(round(x1))), min(h, int(round(y1)))],
                "confidence": round(float(conf), 6),
                "area_fraction": round(area_fraction, 6),
                "centre_distance_normalized": round(centre_distance, 6),
                "score": round(score, 6),
            })
    if not rows:
        raise RuntimeError("YOLO did not find a usable potted-plant candidate")
    rows.sort(key=lambda row: row["score"], reverse=True)
    if target_box is not None:
        from plant_instance_guard import iou
        rows.sort(key=lambda row: iou(row['box'], target_box), reverse=True)
        if iou(rows[0]['box'], target_box) < .3:
            raise RuntimeError('requested target plant was not matched in current head image')
    selected = (rows[0]["box"],
                {"selected": rows[0], "candidates": rows})
    if target_box is None:
        # In the current single-plant scene, upper/lower detections represent
        # parts of the same plant. Include boxes crossing the selected pot axis
        # instead of letting the highest-confidence lower box define its top.
        from ffs_rgb_cutout import pot_anchor
        from plant_instance_guard import associated_pot
        anchor = associated_pot(bgr, rows[0]['box'], pot_anchor(bgr))
        axis = anchor[0] + anchor[2] / 2
        parts = [r['box'] for r in rows if r['box'][0] <= axis <= r['box'][2]]
        if parts:
            whole = [min(b[0] for b in parts), min(b[1] for b in parts),
                     max(b[2] for b in parts), max(b[3] for b in parts)]
            selected = (whole, {'selected': {**rows[0], 'box': whole},
                               'candidates': rows,
                               'strategy': 'single plant: pot-axis-associated box envelope',
                               'original_best_box': rows[0]['box']})
    return (*selected, result) if return_detection else selected


def warm_head_detector(device="0") -> float:
    """Warm the online YOLO predictor while the remote head capture runs."""
    started = time.monotonic()
    from ffs_rgb_cutout import detector_results, load_models, ROOT
    detector, _sam = load_models(ROOT / "yolov8s-world.pt",
                                 ROOT / "mobile_sam.pt")
    dummy = np.zeros((640, 640, 3), dtype=np.uint8)
    detector_results(detector, dummy, device)
    return time.monotonic() - started


def locate_fast(fast: Path, cam="head", snapshot: dict | None = None,
                target_box=None) -> dict:
    """Locate the pot-centred node zone; do not trust thin-branch depth."""
    started = time.monotonic()
    timings = []
    timer = StageTimer("locate.load_rgb_depth_mask_meta")
    rgb_path = fast / "rgb_original.png"
    if not rgb_path.is_file():
        raise RuntimeError(f"not an aim_fast output: {fast}")
    original = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
    meta = read_json(fast / "meta.json") if (fast / "meta.json").is_file() else {}
    if original is None:
        raise RuntimeError("invalid RGB image")
    z, service_mask, K, depth_source, service_mask_source, intrinsics_source = \
        depth_inputs(fast, meta, original.shape[:2])
    timings.append(timer.stop())
    if (not (fast / "plant_white.png").is_file() or
            (cam == "head" and meta.get("cutout", {}).get("head_localization_revision") != HEAD_LOCALIZATION_REVISION) or
            target_box is not None):
        # Robot-resident native capture deliberately skips GPU segmentation.
        # Run the established g38 YOLO-World + MobileSAM path once, then keep
        # its full-resolution silhouette beside the capture for auditing.
        timer = StageTimer("locate.yolo_mobilesam_cutout")
        from ffs_rgb_cutout import export_run
        cut_dir = fast / "locator_cutout"
        manual_box = include_pot = detection = None
        if cam == "head":
            manual_box, selection, detection = select_head_plant_box(
                original, return_detection=True, target_box=target_box)
            meta["head_plant_selection"] = selection
            include_pot = False
        cut = export_run(
            fast,
            cam,
            cut_dir,
            arrays=(original, z),
            manual_box=manual_box,
            include_pot=True if include_pot is None else include_pot,
            minimal=True,
            detection=detection,
        )
        source = cut_dir / "rgb_white_full.png"
        if not source.is_file():
            raise RuntimeError(f"plant cutout did not produce {source}")
        # Both paths are in the same session tree. An atomic rename avoids a
        # second full PNG copy on shared storage.
        source.replace(fast / "plant_white.png")
        binary_source = cut_dir / "plant_mask.png"
        if binary_source.is_file():
            binary_source.replace(fast / "plant_mask.png")
        other_source = cut_dir / "other_plant_mask.png"
        if other_source.is_file():
            other_source.replace(fast / "other_plant_mask.png")
        meta["cutout"] = cut
        write_json(fast / "meta.json", meta)
        timings.append(timer.stop())
    else:
        timings.append({"stage": "locate.yolo_mobilesam_cutout",
                        "seconds": 0.0, "skipped": True})
    timer = StageTimer("locate.mask_intrinsics_depth_geometry")
    mask, bbox, pot = plant_mask_and_boxes(fast, original, meta)

    if cam == "head":
        # Use an inner, green structural band of the selected plant.  This is
        # robust to head roll and avoids both the neighbouring pot and leaf
        # tips at unreliable depth discontinuities.
        x0, y0, x1, y1 = bbox
        bw, bh = x1 - x0, y1 - y0
        structural = np.zeros(mask.shape, bool)
        structural[max(0, int(y0 + .22 * bh)):min(mask.shape[0], int(y0 + .85 * bh)),
                   max(0, int(x0 + .18 * bw)):min(mask.shape[1], int(x0 + .80 * bw))] = True
        hsv = cv2.cvtColor(original, cv2.COLOR_BGR2HSV)
        green = ((hsv[..., 0] >= 25) & (hsv[..., 0] <= 105)
                 & (hsv[..., 1] >= 18))
        support = structural & mask & green
        zpot, npot = dominant_depth(z[support])
        if zpot is None:
            support = structural & mask
            zpot, npot = dominant_depth(z[support])
        near = (support & np.isfinite(z) & (np.abs(z - zpot) <= .025)
                if zpot is not None else np.zeros(mask.shape, bool))
        # The reviewed yellow centre: selected pot axis in X, 48% down the
        # selected plant box in Y. Depth completion does not move this pixel.
        v = y0 + .48 * bh
        pot = [max(0, int(x0 + .18 * bw)), max(0, int(y0 + .22 * bh)),
               min(mask.shape[1], int(x0 + .80 * bw)),
               min(mask.shape[0], int(y0 + .85 * bh))]
        # ``pot`` is intentionally narrowed to the structural plant region
        # above.  Compute x only after that replacement; using the previous
        # detector pot box can put the view centre at the right image edge.
        u = .5 * (pot[0] + pot[2])
    else:
        pm = np.zeros(mask.shape, bool)
        pm[pot[1]:pot[3], pot[0]:pot[2]] = True
        zpot, npot = dominant_depth(z[pm & mask])
        if zpot is None:
            zpot, npot = dominant_depth(z[mask])
        u = .5 * (pot[0] + pot[2])
        v = bbox[1] + .44 * (bbox[3] - bbox[1])
    if zpot is None:
        raise RuntimeError("no stable plant/pot depth cluster was found")
    timings.append(timer.stop())

    # Aim at the central node-bearing region, not at a thin branch pixel.
    pcam = np.array([(u - K["cx"]) / K["fx"] * zpot,
                     (v - K["cy"]) / K["fy"] * zpot, zpot])
    out = {
        "camera": cam, "fast_output": str(fast),
        "strategy": ("selected plant pot-axis centre + MobileSAM semantic "
                     "mask + connected service-depth silhouette"),
        "intrinsics": K,
        "intrinsics_source": intrinsics_source,
        "depth_source": depth_source,
        "depth_mask_source": service_mask_source,
        "point_cloud_used_for_view_planning": False,
        "plant_bbox_xyxy": bbox, "pot_box_xyxy": pot,
        "foreground_pixels": int(mask.sum()),
        "target_pixel_uv": [round(float(u), 2), round(float(v), 2)],
        "target_optical_offset_deg": {
            "right": round(math.degrees(math.atan2(u - K["cx"], K["fx"])), 3),
            "down": round(math.degrees(math.atan2(v - K["cy"], K["fy"])), 3),
        },
        "dominant_depth_m": round(zpot, 6),
        "dominant_depth_support": npot,
        "target_camera_xyz": np.round(pcam, 6).tolist(),
        "warnings": [],
        "head_localization_revision": HEAD_LOCALIZATION_REVISION,
        "plant_scene_mode": "automatic evidence-gated neighbour guard; ambiguous overlap retained",
        "center_strategy": "selected-pot-axis-x + plant-box-48%-y",
        "requested_target_box": target_box,
    }
    h, w = mask.shape
    box_area = max(1, (bbox[2] - bbox[0]) * (bbox[3] - bbox[1]))
    out["mask_fill_ratio_in_box"] = round(float(mask[bbox[1]:bbox[3],
                                                      bbox[0]:bbox[2]].sum())
                                                 / box_area, 5)
    if cam == "head":
        inside_prompt = np.zeros(mask.shape, bool)
        inside_prompt[bbox[1]:bbox[3], bbox[0]:bbox[2]] = True
        finite_depth = np.isfinite(z) & (z > .10)
        unboxed_green = (green & ~inside_prompt & finite_depth &
                         (np.abs(z - zpot) <= .06))
        unboxed_count = int(unboxed_green.sum())
        unboxed_limit = max(2000, int(.02 * box_area))
        out["unboxed_green_depth_pixels"] = unboxed_count
        out["unboxed_green_depth_limit"] = unboxed_limit
        out["canopy_complete_for_dynamic_views"] = (
            unboxed_count <= unboxed_limit)
        if unboxed_count > unboxed_limit:
            out["warnings"].append(
                "YOLO/MobileSAM prompt missed substantial plant-depth green "
                f"outside its box ({unboxed_count} pixels > {unboxed_limit}); "
                "those pixels were recovered for dynamic view geometry")
    if out["mask_fill_ratio_in_box"] > .78:
        out["warnings"].append(
            "plant mask is suspiciously rectangular; inspect the selected "
            "box and target metadata")
    if bbox[0] < .02*w or bbox[2] > .98*w or bbox[1] < .02*h or bbox[3] > .98*h:
        out["warnings"].append(
            "plant canopy/pot bottom touches an image edge; full silhouette may "
            "be clipped, but the central stem target remains usable for wrist planning")
    frac = (bbox[2] - bbox[0]) * (bbox[3] - bbox[1]) / float(w*h)
    if frac < .08:
        out["warnings"].append("plant is small in the head image; move closer before wrist planning")
    if snapshot is None:
        pose = (meta.get("robot_pose", {}).get("after", {}).get("tf")
                or meta.get("robot_pose", {}).get("before", {}).get("tf"))
        if pose is not None:
            snapshot = {"pose_base_camera_xyz_wxyz": pose}
    if snapshot is not None:
        T = pose_T(snapshot["pose_base_camera_xyz_wxyz"])
        pbase = T[:3, :3] @ pcam + T[:3, 3]
        out["target_base_xyz"] = np.round(pbase, 6).tolist()
        out["camera_pose_source"] = "RobotLib.get_tf_transform (calibrated config URDF)"
        if cam == "head":
            finite_depth = np.isfinite(z) & (z > .10) & (z < 5.0)
            # Build the complete target instance in base geometry. Do not
            # collapse it to the dominant camera-depth layer: that layer is
            # only for selecting the coarse node target above.
            geometry_mask, recovery_report = _plant_instance_depth_mask(
                mask, service_mask, z, original, K, T)
            # MobileSAM is the semantic canopy boundary.  The service-depth
            # component above is the safer background filter, but it can lose
            # thin leaves or leaves whose depth return is sparse.  Recover
            # semantic pixels that still have a valid depth inside the
            # selected plant box before applying the neighbour guard.  This
            # makes the pose envelope conservative (extra background can only
            # move a camera outward) without using the raw YOLO rectangle as
            # the final mask.
            bx0, by0, bx1, by1 = [int(v) for v in out["plant_bbox_xyxy"]]
            pad_x, pad_y = int(.04 * mask.shape[1]), int(.04 * mask.shape[0])
            semantic_roi = np.zeros(mask.shape, bool)
            semantic_roi[max(0, by0 - pad_y):min(mask.shape[0], by1 + pad_y),
                         max(0, bx0 - pad_x):min(mask.shape[1], bx1 + pad_x)] = True
            semantic_depth = mask & finite_depth & semantic_roi
            geometry_mask |= semantic_depth
            recovery_report["semantic_depth_recovery_pixels"] = int(
                semantic_depth.sum())
            other = cv2.imread(str(fast / "other_plant_mask.png"), cv2.IMREAD_GRAYSCALE)
            forbidden = other > 0 if other is not None else np.zeros(mask.shape, bool)
            from plant_instance_guard import constrain_seed_and_growth, protect_target_depth_growth
            if forbidden.any():
                before_guard = int(forbidden.sum())
                forbidden = protect_target_depth_growth(
                    geometry_mask, geometry_mask, forbidden)
                out["instance_depth_overlap_preserved_pixels"] = before_guard-int(forbidden.sum())
                cv2.imwrite(str(fast / "other_plant_mask.png"), forbidden.astype(np.uint8)*255)
            out["instance_guard"] = meta.get("cutout", {}).get("instance_guard", {})
            geometry_mask &= ~forbidden
            out["other_plant_boxes"] = meta.get("cutout", {}).get("other_plant_boxes", [])
            out["instance_excluded_pixels"] = int(forbidden.sum())
            out.update({
                "geometry_recovery": recovery_report,
                "depth_mask_recovered_pixels": recovery_report["recovered_shell_pixels"],
            })
            vv, uu = np.nonzero(geometry_mask)
            if len(uu) < 500:
                raise RuntimeError("insufficient target-instance depth mask; reacquire head image before view planning")
            if len(uu) >= 500:
                zz = z[vv, uu].astype(np.float64, copy=False)
                camera_x = (uu.astype(np.float64) - K["cx"]) / K["fx"] * zz
                camera_y = (vv.astype(np.float64) - K["cy"]) / K["fy"] * zz
                # Depth-assisted 2-D mask projection. These scalar XY/Z arrays
                # only convert mask boundary pixels to metres; no PLY, fused
                # cloud, 3-D clustering, or point-cloud centre is involved.
                base_x = (T[0, 0] * camera_x + T[0, 1] * camera_y +
                          T[0, 2] * zz + T[0, 3])
                base_y = (T[1, 0] * camera_x + T[1, 1] * camera_y +
                          T[1, 2] * zz + T[1, 3])
                base_z = (T[2, 0] * camera_x + T[2, 1] * camera_y +
                          T[2, 2] * zz + T[2, 3])
                q10_z, q50_z, q90_z = np.quantile(base_z, [.10, .50, .90])
                # Height and collision share a plant/pot cloud; XY centre and
                # the completed leaf mask remain the reviewed originals.
                from plant_pot_height import build_cloud as build_height_cloud
                _, height_report = build_height_cloud(
                    z, geometry_mask, service_mask, original, K, T, pbase[:2],
                    meta.get("cutout", {}).get("pot_anchor_xywh"))
                out["plant_pot_height"] = height_report
                # Keep the reviewed pot-axis x/y target for both node and
                # view-centre geometry.  A 3-D component median can be
                # pulled sideways by broad leaves or a touching neighbour.
                # The image-ray origin below is separately snapped to the
                # final mask, so a small segmentation hole cannot turn a
                # real boundary intersection into a synthetic estimate.
                view_centre = np.array(
                    [float(pbase[0]), float(pbase[1]), float(q50_z)],
                    dtype=np.float64)
                out["view_target_base_xyz"] = np.round(
                    view_centre, 6).tolist()
                out["plant_base_q10_xyz"] = [
                    round(float(pbase[0]), 6), round(float(pbase[1]), 6),
                    round(float(q10_z), 6)]
                out["plant_base_q90_xyz"] = [
                    round(float(pbase[0]), 6), round(float(pbase[1]), 6),
                    round(float(q90_z), 6)]
                out["plant_robust_height_m"] = round(
                    float(q90_z - q10_z), 6)
                out["view_target_support"] = int(len(uu))
                out["view_target_strategy"] = (
                    "selected pot-axis x/y + completed-instance median height; "
                    "image ray origin snaps to completed target mask")
                out["view_geometry_strategy"] = (
                    "MobileSAM semantic mask + valid-depth ROI union + "
                    "connected service_mask silhouette; radial mask edge + requested 9/10cm")
                out["semantic_mask_pixels"] = int(mask.sum())
                out["semantic_green_canopy_pixels"] = recovery_report["seed_component_pixels"]
                out["combined_view_mask_pixels"] = int(geometry_mask.sum())
                geometry_mask_path = fast / "view_geometry_mask.png"
                cv2.imwrite(str(geometry_mask_path),
                            geometry_mask.astype(np.uint8) * 255)
                out["view_geometry_mask"] = geometry_mask_path.name
                # In the head RGB view, trace the line from the projected
                # candidate wrist-camera optical centre toward the unchanged
                # pot-axis centre. The last combined-mask pixel on the outward
                # ray is the near leaf boundary for that camera. Height still
                # comes from the original robust depth statistics.
                from export_pre_camera_flange_candidates import (
                    MIN_CAMERA_CENTER_RADIUS_M, VIEW_SPECS, height_targets)
                lower, upper = height_targets(out)
                out["plant_directional_edges"] = []
                from head_ray_geometry import image_mask_ray_edge as resolve_edge
                # Project the completed 3-D instance centre into the head
                # image and snap it to a real combined-mask pixel.  This is
                # the common origin for all four radial edge intersections.
                centre_camera = T[:3, :3].T @ (view_centre - T[:3, 3])
                if centre_camera[2] <= .10:
                    raise RuntimeError("completed plant centre projects behind head camera")
                view_centre_uv = np.array([
                    K["fx"] * centre_camera[0] / centre_camera[2] + K["cx"],
                    K["fy"] * centre_camera[1] / centre_camera[2] + K["cy"],
                ])
                distances = ((uu.astype(np.float64) - view_centre_uv[0]) ** 2 +
                             (vv.astype(np.float64) - view_centre_uv[1]) ** 2)
                centre_index = int(np.argmin(distances))
                ray_centre_uv = [float(uu[centre_index]), float(vv[centre_index])]
                out["view_geometry_centre_pixel_uv"] = ray_centre_uv
                out["view_geometry_centre_pixel_offset_px"] = round(
                    float(math.sqrt(distances[centre_index])), 3)
                try:
                    for _, _, _, azimuth, clearance, band in VIEW_SPECS:
                        out["plant_directional_edges"].append(resolve_edge(
                            geometry_mask, z, T, K,
                            lower if band == "middle_lower" else upper,
                            ray_centre_uv, azimuth, clearance,
                            MIN_CAMERA_CENTER_RADIUS_M))
                except RuntimeError as exc:
                    out["view_geometry_valid"] = False
                    out["view_geometry_error"] = str(exc)
                    write_json(fast / "plant_target.json", out)
                    raise
                out["view_geometry_valid"] = True
                out["view_geometry_strategy"] = (
                    "head-RGB projected camera-centre rays intersect "
                        "MobileSAM/valid-depth union + connected service-depth mask; requested 9/10cm")
                out["outline_clipped"] = any(
                    row["outline_clipped"] for row in out["plant_directional_edges"])
                out["view_geometry_revision"] = "ray-envelope-plant-support-v2"
                for row in out["plant_directional_edges"]:
                    if row["outline_clipped"] or row["edge_estimated"]:
                        out["warnings"].append(
                            f"view {row['azimuth_deg']:+g}: {row['edge_source']}; "
                        "continue with observed/estimated plant extent + requested 9/10cm")
                overlay = original.copy()
                for row in out["plant_directional_edges"]:
                    centre_uv = tuple(np.rint(row["centre_pixel_uv"]).astype(int))
                    edge_uv = tuple(row["edge_pixel_uv"])
                    cv2.line(overlay, centre_uv, edge_uv, (0, 0, 255), 2)
                    cv2.circle(overlay, edge_uv, 6, (100, 100, 100), -1)
                cv2.imwrite(str(fast / "view_outline_rays.jpg"), overlay)
    # The overlay is useful only for manual diagnosis and is not consumed by
    # planning.  Do not encode/write it on the online path unless explicitly
    # requested.
    keep_debug_image = os.environ.get(
        "POINTCLOUD_KEEP_DEBUG_IMAGES", "0").lower() not in (
            "0", "false", "no", "off")
    if keep_debug_image:
        debug = original.copy()
        cv2.rectangle(debug, tuple(bbox[:2]), tuple(bbox[2:]), (0, 220, 255), 3)
        cv2.rectangle(debug, tuple(pot[:2]), tuple(pot[2:]), (255, 100, 0), 3)
        cv2.drawMarker(debug, (int(round(u)), int(round(v))), (0, 0, 255),
                       cv2.MARKER_CROSS, 32, 3)
        cv2.putText(debug, f"coarse target z={zpot:.3f}m", (20, 38),
                    cv2.FONT_HERSHEY_SIMPLEX, .9, (0, 0, 255), 2,
                    cv2.LINE_AA)
        cv2.imwrite(str(fast / "plant_target_debug.jpg"), debug)
    out["debug_image_written"] = keep_debug_image
    write_json(fast / "plant_target.json", out)
    write_report(fast / "timing_locate.json", started, timings,
                 command="three_view_fast.locate_fast", camera=cam,
                 total_seconds=round(sum(row["seconds"] for row in timings), 3))
    return out
