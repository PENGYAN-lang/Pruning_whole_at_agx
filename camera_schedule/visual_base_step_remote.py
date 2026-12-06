#!/usr/bin/env python3
"""Execute one short, odometry-bounded visual chassis approach step.

This helper is deliberately mapless.  A G38 perception process supplies a
fresh plant point in the current robot base frame.  The helper first turns to
that bearing, then drives a bounded distance, and always stops and reapplies
the parking brake.  It is for the supervised, obstacle-free lab corridor only.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, "/home/corenetic/pruning_runtime")
from RobotLib import Robot  # noqa: E402


# This helper runs on X86.  The proven ee_pose chassis driver connects to the
# controller through the X86 endpoint; keep it configurable for deployments.
CONTROLLER = "192.168.23.204:50051"
STOW = Path("/home/corenetic/pruning_runtime/navigation_stow.json")
CONFIRM = "MOVE_BASE_VISUAL_ODOM_STEP"
TRAVEL_INDICES = (*range(0, 3), *range(5, 19))
FIXED_TRUNK_Q = [math.radians(-15.0), math.radians(30.0), 0.0]


def value(result, label):
    if not isinstance(result, tuple) or len(result) < 2 or not result[0]:
        raise RuntimeError(f"{label} failed: {result!r}")
    return result[1]


def wrapped(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose2(robot):
    result = robot.get_chassis_odom()
    if not isinstance(result, tuple) or len(result) < 2 or not result[0]:
        raise RuntimeError(f"chassis odometry failed: {result!r}")
    pose = [float(v) for v in result[1][:7]]
    if len(pose) < 7:
        raise RuntimeError(f"invalid chassis odometry pose: {pose!r}")
    qw, qz = pose[3], pose[6]
    yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)
    return pose[0], pose[1], yaw, pose


def full_q(robot):
    q = [float(v) for v in value(robot.get_robot_joint_state(),
                                  "joint state")[:19]]
    if len(q) != 19:
        raise RuntimeError("RobotLib returned fewer than 19 joints")
    return q


def require_stow(robot, q, target=None):
    if target is None:
        if not STOW.is_file():
            raise RuntimeError("navigation stow has not been registered")
        saved = json.loads(STOW.read_text(encoding="utf-8"))
        target = [float(v) for v in saved["full_q"]]
        target[:3] = FIXED_TRUNK_Q
    if len(target) != 19 or not all(math.isfinite(v) for v in (*target, *q)):
        raise RuntimeError("invalid travel posture or joint feedback")
    error = max(abs(q[i] - target[i]) for i in TRAVEL_INDICES)
    if error > .035:
        raise RuntimeError(
            "trunk/arms are not in fixed travel stow: "
            f"error={error:.4f}rad")
    return error


def ensure_safe(robot, target=None):
    q = full_q(robot)
    estop = int(value(robot.get_emergency_stop_state(), "emergency stop"))
    collision = int(value(robot.get_collision_status(q), "collision query"))
    stow_error = require_stow(robot, q, target)
    brake = robot.get_chassis_brake_on()
    if estop != 0 or collision != 0:
        raise RuntimeError(f"unsafe state: estop={estop}, collision={collision}")
    if (not isinstance(brake, tuple) or len(brake) < 2
            or not brake[0] or not brake[1]):
        raise RuntimeError(f"parking brake must be on before a step: {brake!r}")
    return q, stow_error


def command(robot, linear, angular):
    if not robot.set_chassis_velocity(float(linear), float(angular)):
        raise RuntimeError(
            f"set_chassis_velocity rejected: linear={linear}, angular={angular}")


def wait_state(robot, method_name, expected, timeout=3.0):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = getattr(robot, method_name)()
        if (isinstance(last, (tuple, list)) and len(last) >= 2
                and bool(last[0]) and bool(last[1]) is expected):
            return last
        time.sleep(.05)
    raise RuntimeError(f"{method_name} did not reach {expected}: {last!r}")


def live_guard(robot):
    estop = int(value(robot.get_emergency_stop_state(), "emergency stop"))
    if estop != 0:
        raise RuntimeError(f"emergency stop changed during base step: {estop}")


def rotate(robot, target_delta, speed=.14):
    if abs(target_delta) <= math.radians(1.5):
        return 0.0
    _x, _y, start_yaw, _pose = pose2(robot)
    deadline = time.monotonic() + max(8.0, abs(target_delta) / speed + 6.0)
    started = time.monotonic()
    while True:
        _x, _y, yaw, _pose = pose2(robot)
        turned = wrapped(yaw - start_yaw)
        remaining = wrapped(target_delta - turned)
        if abs(remaining) <= math.radians(1.2):
            command(robot, 0.0, 0.0)
            return turned
        if time.monotonic() >= deadline:
            raise RuntimeError(
                f"visual base rotation timed out: remaining={math.degrees(remaining):.2f}deg")
        elapsed = time.monotonic() - started
        if (elapsed >= 3.0
                and abs(turned) < math.radians(.15)):
            raise RuntimeError(
                "chassis accepted angular velocity but odometry did not move "
                "within 3s; check robot power/control ownership")
        live_guard(robot)
        # Some chassis firmware has a low-speed dead band.  Start gently, then
        # make one bounded increase instead of waiting until the long timeout.
        active_speed = speed if elapsed < 1.2 else max(speed, .18)
        command(robot, 0.0, math.copysign(active_speed, remaining))
        time.sleep(.05)  # 20 Hz, matching the engineer-tested chassis driver.


def translate(robot, target_distance, speed=.10):
    if target_distance <= .012:
        return 0.0
    sx, sy, _yaw, _pose = pose2(robot)
    deadline = time.monotonic() + max(8.0, target_distance / speed + 8.0)
    started = time.monotonic()
    while True:
        x, y, _yaw, _pose = pose2(robot)
        travelled = math.hypot(x - sx, y - sy)
        if travelled >= target_distance - .008:
            command(robot, 0.0, 0.0)
            return travelled
        if time.monotonic() >= deadline:
            raise RuntimeError(
                f"visual base translation timed out: travelled={travelled:.3f}m")
        elapsed = time.monotonic() - started
        if elapsed >= 3.0 and travelled < .005:
            raise RuntimeError(
                "chassis accepted linear velocity but odometry did not move "
                "within 3s; check robot power/control ownership")
        live_guard(robot)
        active_speed = speed if elapsed < 1.5 else max(speed, .15)
        command(robot, active_speed, 0.0)
        time.sleep(.05)  # 20 Hz, matching the engineer-tested chassis driver.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("x", type=float)
    parser.add_argument("y", type=float)
    parser.add_argument("z", type=float)
    parser.add_argument("--standoff", type=float, required=True)
    parser.add_argument("--max-travel", type=float, default=1.25)
    parser.add_argument("--go", action="store_true")
    parser.add_argument("--agx-travel", action="store_true")
    parser.add_argument("--confirm", default="")
    args = parser.parse_args()

    distance = math.hypot(args.x, args.y)
    bearing = math.atan2(args.y, args.x)
    min_range = .38 if args.agx_travel else .42
    if not min_range <= distance <= 3.2:
        raise RuntimeError(f"visual target range outside [{min_range:.2f},3.2]m: {distance:.3f}m")
    if abs(bearing) > math.radians(42):
        raise RuntimeError(f"visual target bearing too large: {math.degrees(bearing):.2f}deg")
    min_standoff = .41 if args.agx_travel else .50
    if not min_standoff <= args.standoff <= 1.00:
        raise RuntimeError(f"standoff outside [{min_standoff:.2f},1.00]m")
    if not .05 <= args.max_travel <= 1.30:
        raise RuntimeError("max-travel outside [.05,1.30]m")
    travel = min(max(0.0, distance - args.standoff), args.max_travel)

    controller, stow_target = CONTROLLER, None
    if args.agx_travel:
        from lab_agx_travel_profile import CONTROLLER as controller, STOW_FULL as stow_target
    robot = Robot(controller, "", "")
    time.sleep(2.0)
    _q, stow_error = ensure_safe(robot, stow_target)
    before = pose2(robot)[3]
    preview = {
        "schema": "monte02_visual_odom_step_v1",
        "motion_performed": False,
        "target_base_xyz": [args.x, args.y, args.z],
        "target_range_m": distance,
        "target_bearing_deg": math.degrees(bearing),
        "requested_standoff_m": args.standoff,
        "bounded_travel_m": travel,
        "navigation_stow_error_rad": stow_error,
        "odom_before": before,
    }
    if not args.go:
        print("JSONSTART" + json.dumps(preview) + "JSONEND")
        return
    if args.confirm != CONFIRM:
        raise SystemExit(f"required: --confirm {CONFIRM}")

    turned = moved = 0.0
    brake_request = False
    brake_after = None
    try:
        if args.agx_travel:
            from lab_agx_travel_profile import prepare_chassis
            prepare_chassis(robot, power_settle_s=3.0)
        else:
            if not robot.set_robot_power_on(True):
                raise RuntimeError("set_robot_power_on(True) rejected")
            # On this controller build get_robot_power_on() is known to keep
            # returning (True, False) even after a successful takeover.  The
            # project handoff explicitly forbids gating motion on that readback.
            # Give the accepted power request the same settling time used by the
            # proven arm takeover path, then verify the chassis' own enable state.
            time.sleep(3.0)
            command(robot, 0.0, 0.0)
            # Match the engineer-tested ee_pose driver: disable the drivetrain
            # before changing the brake, then verify both transitions.
            enabled = robot.get_chassis_enable()
            if isinstance(enabled, (tuple, list)) and len(enabled) >= 2 \
                    and bool(enabled[0]) and bool(enabled[1]):
                if not robot.set_chassis_enable(False):
                    raise RuntimeError("failed to disable chassis before release")
                wait_state(robot, "get_chassis_enable", False)
            if not robot.set_chassis_brake_on(False):
                raise RuntimeError("parking brake release rejected")
            wait_state(robot, "get_chassis_brake_on", False)
            if not robot.set_chassis_enable(True):
                raise RuntimeError("set_chassis_enable(True) rejected")
            wait_state(robot, "get_chassis_enable", True)
        turned = rotate(robot, bearing)
        moved = translate(robot, travel)
    finally:
        try:
            command(robot, 0.0, 0.0)
        except Exception:
            pass
        # Mirror the engineer driver shutdown: zero -> disable -> brake hold.
        robot.set_chassis_enable(False)
        brake_request = bool(robot.set_chassis_brake_on(True))
        time.sleep(.25)
        brake_after = robot.get_chassis_brake_on()
    if (not brake_request or not isinstance(brake_after, tuple)
            or len(brake_after) < 2 or not brake_after[0]
            or not brake_after[1]):
        raise RuntimeError(
            f"parking brake not confirmed after visual step: {brake_after!r}")
    report = {
        **preview,
        "motion_performed": True,
        "turned_deg": math.degrees(turned),
        "travelled_odom_m": moved,
        "odom_after": pose2(robot)[3],
        "brake_after": list(brake_after),
    }
    print("JSONSTART" + json.dumps(report) + "JSONEND")


if __name__ == "__main__":
    main()
