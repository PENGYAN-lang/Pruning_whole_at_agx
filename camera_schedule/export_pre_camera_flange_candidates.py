#!/usr/bin/env python3
"""Export four camera viewpoints as robot-base wrist-roll flange poses.

This module performs rigid-transform math only. It does not import RobotLib,
run IK, check a path, enable an arm, or command robot motion.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


DEFAULT_EE_POSE = Path(os.environ.get(
    "GRASPGENX_EE_POSE_DIR",
    str(Path(__file__).resolve().parent.parent /
        "Pruning_GraspGenX" / "scripts" / "ee_pose"),
))
DEFAULT_OUTPUT = DEFAULT_EE_POSE / "pre-camera_roll_flange_candidates.json"
_CONFIG_ROOT = Path(os.environ.get(
    "PRE_CAMERA_CONFIG_ROOT",
    "/mnt/nova_ssd/offline_pruning_from_g32/pruning/robot_config_copy/v2",
))
DEFAULT_URDF = Path(os.environ.get(
    "WHOLE_BODY_URDF_PATH", str(_CONFIG_ROOT / "monte02_description.urdf")
))
_DUAL_ARM_KINEMATICS = DEFAULT_URDF.parent / "kinematic_results" / \
    "dual_arm_calibrated_kinematics.yaml"
DEFAULT_KINEMATICS = {
    "left": _DUAL_ARM_KINEMATICS,
    "right": _DUAL_ARM_KINEMATICS,
}
FLANGE_LINK = {
    "left": "link_l7_wrist_roll",
    "right": "link_r7_wrist_roll",
}
CAMERA_LINK = {
    "left": "link_lt_sensor_rgbd",
    "right": "link_rt_sensor_rgbd",
}
_NEAR_VIEW_AZIMUTH_DEG = float(os.environ.get(
    "PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG", "37.5"))
if (not math.isfinite(_NEAR_VIEW_AZIMUTH_DEG)
        or not 20.0 <= _NEAR_VIEW_AZIMUTH_DEG <= 80.0):
    raise ValueError(
        "PRE_CAMERA_NEAR_VIEW_AZIMUTH_DEG must be finite and in [20, 80]")
_SIDE_VIEW_AZIMUTH_DEG = float(os.environ.get(
    "PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG", "95.0"))
if (not math.isfinite(_SIDE_VIEW_AZIMUTH_DEG)
        or not 20.0 <= _SIDE_VIEW_AZIMUTH_DEG <= 135.0):
    raise ValueError(
        "PRE_CAMERA_SIDE_VIEW_AZIMUTH_DEG must be finite and in [20, 135]")
_CAMERA_RADIUS_SCALE = float(os.environ.get(
    "PRE_CAMERA_RADIUS_SCALE", "1.0"))
if (not math.isfinite(_CAMERA_RADIUS_SCALE) or _CAMERA_RADIUS_SCALE <= 0.0):
    raise ValueError("PRE_CAMERA_RADIUS_SCALE must be positive and finite")
_NEAR_RADIUS_SCALE = float(os.environ.get(
    "PRE_CAMERA_NEAR_RADIUS_SCALE", str(_CAMERA_RADIUS_SCALE)))
_SIDE_RADIUS_SCALE = float(os.environ.get(
    "PRE_CAMERA_SIDE_RADIUS_SCALE", str(_CAMERA_RADIUS_SCALE)))
for _name, _value in (("PRE_CAMERA_NEAR_RADIUS_SCALE", _NEAR_RADIUS_SCALE),
                      ("PRE_CAMERA_SIDE_RADIUS_SCALE", _SIDE_RADIUS_SCALE)):
    if not math.isfinite(_value) or _value <= 0.0:
        raise ValueError(f"{_name} must be positive and finite")

VIEW_SPECS = (
    # index, label, side, azimuth_deg, requested edge clearance, height band
    # The near pair uses 9 cm; the side pair uses 10 cm.  These are edge
    # clearances, not a fixed camera-to-centre distance.
    (1, "left_near", "left", _NEAR_VIEW_AZIMUTH_DEG, 0.09, "middle_lower"),
    (2, "right_near", "right", -_NEAR_VIEW_AZIMUTH_DEG, 0.09, "middle_lower"),
    (3, "left_side", "left", _SIDE_VIEW_AZIMUTH_DEG, 0.10, "middle_upper"),
    (4, "right_side", "right", -_SIDE_VIEW_AZIMUTH_DEG, 0.10, "middle_upper"),
)
MIN_EDGE_CLEARANCE_M = float(os.environ.get(
    "PRE_CAMERA_MIN_EDGE_CLEARANCE_M", "0.05"))
# Deliberately no fixed camera-to-centre safety floor.  Every plant uses its
# measured ray edge plus the requested 9/10 cm clearance.
MIN_CAMERA_CENTER_RADIUS_M = 0.0


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def inv(transform):
    result = [[0.0] * 4 for _ in range(4)]
    result[3][3] = 1.0
    for i in range(3):
        for j in range(3):
            result[i][j] = transform[j][i]
    for i in range(3):
        result[i][3] = -sum(
            result[i][j] * transform[j][3] for j in range(3))
    return result


def rpy_transform(xyz, rpy):
    roll, pitch, yaw = [float(value) for value in rpy]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    return [[rotation[i][j] if j < 3 else float(xyz[i])
             for j in range(4)] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]


def quaternion(rotation):
    trace = sum(rotation[i][i] for i in range(3))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        values = [
            0.25 * scale,
            (rotation[2][1] - rotation[1][2]) / scale,
            (rotation[0][2] - rotation[2][0]) / scale,
            (rotation[1][0] - rotation[0][1]) / scale,
        ]
    elif rotation[0][0] > rotation[1][1] and rotation[0][0] > rotation[2][2]:
        scale = math.sqrt(
            1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2]) * 2.0
        values = [
            (rotation[2][1] - rotation[1][2]) / scale,
            0.25 * scale,
            (rotation[0][1] + rotation[1][0]) / scale,
            (rotation[0][2] + rotation[2][0]) / scale,
        ]
    elif rotation[1][1] > rotation[2][2]:
        scale = math.sqrt(
            1.0 + rotation[1][1] - rotation[0][0] - rotation[2][2]) * 2.0
        values = [
            (rotation[0][2] - rotation[2][0]) / scale,
            (rotation[0][1] + rotation[1][0]) / scale,
            0.25 * scale,
            (rotation[1][2] + rotation[2][1]) / scale,
        ]
    else:
        scale = math.sqrt(
            1.0 + rotation[2][2] - rotation[0][0] - rotation[1][1]) * 2.0
        values = [
            (rotation[1][0] - rotation[0][1]) / scale,
            (rotation[0][2] + rotation[2][0]) / scale,
            (rotation[1][2] + rotation[2][1]) / scale,
            0.25 * scale,
        ]
    norm = math.sqrt(sum(value * value for value in values))
    values = [value / norm for value in values]
    return [-value for value in values] if values[0] < 0.0 else values


def transform_pose(transform):
    values = [transform[i][3] for i in range(3)]
    values.extend(quaternion([row[:3] for row in transform[:3]]))
    return [round(float(value), 9) for value in values]


def unit(vector):
    norm = math.sqrt(sum(value * value for value in vector))
    if norm < 1e-10:
        raise ValueError("zero-length vector")
    return [value / norm for value in vector]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def look_transform(camera, target):
    """Return an OpenCV optical camera pose: +X right, +Y down, +Z forward."""
    forward = unit([target[i] - camera[i] for i in range(3)])
    down = [0.0, 0.0, -1.0]
    image_down = [down[i] - dot(down, forward) * forward[i]
                  for i in range(3)]
    if math.sqrt(dot(image_down, image_down)) < 1e-5:
        image_down = [0.0, 1.0, 0.0]
    image_down = unit(image_down)
    image_right = unit(cross(image_down, forward))
    image_down = unit(cross(forward, image_right))
    result = [[0.0] * 4 for _ in range(4)]
    result[3][3] = 1.0
    for i in range(3):
        result[i][0] = image_right[i]
        result[i][1] = image_down[i]
        result[i][2] = forward[i]
        result[i][3] = float(camera[i])
    return result


def parse_values(text, expected):
    values = [float(value) for value in (text or "").split()]
    if len(values) != expected:
        raise ValueError(f"expected {expected} values, got {text!r}")
    return values


def flange_camera_transform(side: str, urdf_path: Path,
                            kinematics_path: Path):
    urdf_path = Path(urdf_path).expanduser().resolve()
    kinematics_path = Path(kinematics_path).expanduser().resolve()
    expected_kinematics = (
        urdf_path.parent / "kinematic_results" /
        "dual_arm_calibrated_kinematics.yaml"
    )
    if kinematics_path != expected_kinematics.resolve():
        raise ValueError(
            "Camera transform must use the combined calibration YAML "
            f"{expected_kinematics}; got {kinematics_path}"
        )
    motion_urdf = os.environ.get("WHOLE_BODY_URDF_PATH")
    if motion_urdf:
        motion_urdf = Path(motion_urdf).expanduser().resolve()
        if urdf_path.read_bytes() != motion_urdf.read_bytes():
            raise ValueError(
                f"Camera-planning URDF {urdf_path} differs from motion URDF "
                f"{motion_urdf}; refusing mixed-calibration camera poses"
            )
    tree = ET.parse(urdf_path)
    joints = {}
    for joint in tree.getroot().findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        origin = joint.find("origin")
        xyz = parse_values(origin.get("xyz", "0 0 0") if origin is not None
                           else "0 0 0", 3)
        rpy = parse_values(origin.get("rpy", "0 0 0") if origin is not None
                           else "0 0 0", 3)
        joints[child.get("link")] = {
            "name": joint.get("name"),
            "parent": parent.get("link"),
            "transform": rpy_transform(xyz, rpy),
        }

    calibration = yaml.safe_load(kinematics_path.read_text(encoding="utf-8"))
    overrides = calibration.get("kinematics", {})
    chain = []
    child = CAMERA_LINK[side]
    while child != FLANGE_LINK[side]:
        if child not in joints:
            raise RuntimeError(
                f"URDF has no chain from {FLANGE_LINK[side]} to {CAMERA_LINK[side]}")
        row = joints[child]
        override = overrides.get(row["name"])
        if override is not None:
            yaml_transform = rpy_transform(
                [override["x"], override["y"], override["z"]],
                [override["roll"], override["pitch"], override["yaw"]])
            max_abs_error = max(
                abs(yaml_transform[i][j] - row["transform"][i][j])
                for i in range(4) for j in range(4)
            )
            if max_abs_error > 1e-12:
                raise ValueError(
                    f"Calibration YAML joint {row['name']} differs from "
                    f"{urdf_path} by up to {max_abs_error:.12g}; refusing "
                    "camera pose generation"
                )
        chain.append(row["transform"])
        child = row["parent"]
    result = rpy_transform([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    for transform in reversed(chain):
        result = mm(result, transform)
    return result


def height_targets(location):
    centre = location.get("view_target_base_xyz", location.get("target_base_xyz"))
    if not isinstance(centre, list) or len(centre) != 3:
        raise RuntimeError("plant target has no base-frame overview centre")
    height_report = location.get("plant_pot_height")
    if isinstance(height_report, dict):
        low = float(height_report["bottom_z_m"])
        high = float(height_report["top_z_m"])
        if not (math.isfinite(low) and math.isfinite(high) and high > low):
            raise RuntimeError("invalid plant/pot cloud height")
        height = high - low
        return ([float(centre[0]), float(centre[1]), low + 0.35 * height],
                [float(centre[0]), float(centre[1]), low + 0.65 * height])
    q10 = location.get("plant_base_q10_xyz")
    q90 = location.get("plant_base_q90_xyz")
    if (isinstance(q10, list) and len(q10) == 3 and
            isinstance(q90, list) and len(q90) == 3):
        low, high = sorted((float(q10[2]), float(q90[2])))
        height = max(0.08, high - low)
        # Same adaptive height bands as camera_schedule: views 1/2 are the
        # lower pair and views 3/4 the upper pair.
        lower_z = low + 0.35 * height
        upper_z = low + 0.65 * height
    else:
        lower_z = float(centre[2]) - 0.04
        upper_z = float(centre[2]) + 0.04
    return ([float(centre[0]), float(centre[1]), lower_z],
            [float(centre[0]), float(centre[1]), upper_z])


def adaptive_radius(location, azimuth, requested_clearance):
    """Return canopy edge + sensor-safe clearance for one view direction."""
    if (not math.isfinite(MIN_EDGE_CLEARANCE_M)
            or MIN_EDGE_CLEARANCE_M <= 0.0):
        raise ValueError("PRE_CAMERA_MIN_EDGE_CLEARANCE_M must be positive")
    # A clipped contour is an explicitly accepted visible-boundary estimate.
    # Keep its measured/estimated extent and add the requested clearance.
    rows = location.get("plant_directional_edges") or []
    match = min(
        (row for row in rows
         if isinstance(row, dict)
         and isinstance(row.get("azimuth_deg"), (int, float))
         and isinstance(row.get("edge_distance_from_center_m"), (int, float))),
        key=lambda row: abs(float(row["azimuth_deg"]) - azimuth),
        default=None,
    )
    if match is None or abs(float(match["azimuth_deg"]) - azimuth) > 0.25:
        # A missing directional sample must not stop the full capture.  Use a
        # conservative 30 cm camera radius, while keeping the requested
        # clearance in the metadata.  This is only a last-resort directional
        # fallback; normal runs use the final mask/envelope intersection.
        return 0.30, None, max(requested_clearance, MIN_EDGE_CLEARANCE_M), \
            "fixed 0.30m fallback (directional plant edge unavailable)"
    # Keep the established behaviour: the ray resolver records whether the
    # contour was direct or estimated, and the operator can inspect that
    # metadata.  Do not turn a small iterative ray residual into a hard
    # failure at candidate export; this path must remain compatible with the
    # original four-view workflow.
    edge = max(0.0, float(match["edge_distance_from_center_m"]))
    clearance = max(float(requested_clearance), MIN_EDGE_CLEARANCE_M)
    radius = max(edge + clearance, MIN_CAMERA_CENTER_RADIUS_M)
    floor_note = ("; camera-centre safety floor applied"
                  if MIN_CAMERA_CENTER_RADIUS_M > edge + clearance
                  else "")
    return radius, edge, radius - edge, \
        (str(match.get("method", "mask ray edge")) + floor_note)


def build_candidates(location: dict, source: Path,
                     urdf_path: Path = DEFAULT_URDF,
                     kinematics=None):
    kinematics = dict(kinematics or DEFAULT_KINEMATICS)
    flange_camera = {
        side: flange_camera_transform(side, urdf_path, Path(kinematics[side]))
        for side in ("left", "right")
    }
    lower_target, upper_target = height_targets(location)
    result = {
        "frame": "link_b0_base",
        "pose_format": "xyz_wxyz",
        "flange_type": "wrist_roll",
        "computed_from": str(source),
        "formula": (
            "T_base_from_wrist_roll = T_base_from_camera @ "
            "inverse(T_wrist_roll_from_camera)"),
        "robot_urdf": str(urdf_path),
        "kinematic_files": {
            side: str(kinematics[side]) for side in ("left", "right")},
        "flange_links": {
            "left_wrist_roll_flange": FLANGE_LINK["left"],
            "right_wrist_roll_flange": FLANGE_LINK["right"],
        },
        "camera_links": {
            "left_camera": CAMERA_LINK["left"],
            "right_camera": CAMERA_LINK["right"],
        },
        "motion_planning_performed": False,
        "ik_checked": False,
        "collision_checked": False,
        "view_order": [row[1] for row in VIEW_SPECS],
        "camera_views": {},
        "left_wrist_roll_flange": {},
        "right_wrist_roll_flange": {},
    }
    for index, label, side, azimuth, requested_clearance, band in VIEW_SPECS:
        target = lower_target if band == "middle_lower" else upper_target
        radius, edge_distance, clearance, radius_strategy = adaptive_radius(
            location, azimuth, requested_clearance)
        radius_scale = (_NEAR_RADIUS_SCALE
                        if band == "middle_lower" else _SIDE_RADIUS_SCALE)
        radius *= radius_scale
        radius_strategy += f"; radius_scale={radius_scale:.3f}"
        angle = math.radians(azimuth)
        camera = [
            target[0] - radius * math.cos(angle),
            target[1] + radius * math.sin(angle),
            target[2],
        ]
        base_camera = look_transform(camera, target)
        base_flange = mm(base_camera, inv(flange_camera[side]))
        group = f"{side}_wrist_roll_flange"
        container = f"camera_view_{index}"
        key = (
            f"TARGET_IN_ROBOT_BASE_{group}_view_{index}_candidate_1")
        result[group][container] = {key: transform_pose(base_flange)}
        result["camera_views"][container] = {
            "label": label,
            "side": side,
            "azimuth_deg": azimuth,
            "radius_m": radius,
            "requested_edge_clearance_m": requested_clearance,
            "effective_edge_clearance_m": clearance,
            "minimum_edge_clearance_m": MIN_EDGE_CLEARANCE_M,
            "plant_edge_distance_from_center_m": edge_distance,
            "radius_strategy": radius_strategy,
            "elevation_deg": 0.0,
            "roll_deg": 0.0,
            "height_band": band,
            "look_at_base_xyz": [round(value, 9) for value in target],
            "target_base_camera_xyz_wxyz": transform_pose(base_camera),
        }
        edge_report = next((row for row in location.get('plant_directional_edges', [])
                            if abs(float(row['azimuth_deg'])-azimuth) < .25), {})
        result['camera_views'][container].update({
            'edge_pixel_uv': edge_report.get('edge_pixel_uv'),
            'edge_source': edge_report.get('edge_source', edge_report.get('method')),
            'edge_estimated': edge_report.get('edge_estimated', False),
            'outline_clipped': edge_report.get('outline_clipped', False),
            'boundary_policy': edge_report.get('boundary_policy'),
        })
        reconstructed = mm(base_flange, flange_camera[side])
        error = max(abs(reconstructed[i][j] - base_camera[i][j])
                    for i in range(4) for j in range(4))
        if error > 1e-9:
            raise RuntimeError(f"{label} flange/camera reconstruction failed: {error}")
    return result


def export_candidates(source: Path, output: Path = DEFAULT_OUTPUT):
    source = source.resolve()
    location = json.loads(source.read_text(encoding="utf-8"))
    result = build_candidates(location, source)
    output = output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(f".{output.name}.tmp")
    temporary.write_text(
        json.dumps(result, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8")
    temporary.replace(output)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("plant_target", type=Path)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    result = export_candidates(args.plant_target, args.output)
    print(args.output.resolve())
    print(json.dumps({
        "view_order": result["view_order"],
        "motion_planning_performed": result["motion_planning_performed"],
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
