#!/usr/bin/env python3
"""Move to the next greenhouse plant using odometry and the X86 RobotLib."""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time


CONTROLLER = "192.168.11.3:50051"
CONFIRM = "MOVE_NEXT_PLANT_RIGHT_90_FORWARD_38CM_LEFT_90"  # compatibility token; distance is 0.475 m
RUNTIME = "/home/corenetic/pruning_runtime"
PERIOD_S = 0.05
# The chassis odometry closes at the nominal angle while the physical base
# continues farther than the odometry reports.  Keep the route action named
# "90" for compatibility, but stop at the empirically compensated target.
TURN_RAD = math.radians(86.1)
DISTANCE_M = 0.475
TURN_TOLERANCE_RAD = math.radians(1.5)
DISTANCE_TOLERANCE_M = 0.005
FINAL_POSITION_TOLERANCE_M = 0.05
HEADING_REFINEMENT_TARGET_RAD = math.radians(2.0)
MAX_HEADING_CORRECTION_RAD = math.radians(8.0)
MAX_ANGULAR_RAD_S = 0.25
MIN_ANGULAR_RAD_S = 0.06
# The chassis velocity RPC is not a position command.  Keep the approach to
# the fixed 90 degree target deliberately slower than the generic row-turn
# limit so a delayed zero-velocity packet cannot carry the base another
# 15--20 degrees past the target.
FIXED_TURN_MAX_ANGULAR_RAD_S = 0.14
FIXED_TURN_SLOW_ANGULAR_RAD_S = 0.08
FIXED_TURN_SLOW_ERROR_RAD = math.radians(12.0)
FIXED_TURN_STABLE_SAMPLES = 4
LINEAR_SPEED_M_S = 0.10
MIN_LINEAR_SPEED_M_S = 0.025
STOW_ARMS = [
    -0.322886, 0.055851, -0.095993, 1.478313, -0.047124, 0.945968, -0.162315,
    -0.291469, 0.082031, -0.080285, 1.445133, -0.001745, 0.949095, -0.186576,
]
STOW_FULL = [-0.3, 0.6, 0.0, 0.28, 0.0, *STOW_ARMS]


def require_state(result, label):
    if not isinstance(result, (tuple, list)) or len(result) < 2 or not result[0]:
        raise RuntimeError(f"{label} failed: {result!r}")
    return result[1:]


def wrapped(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_yaw(pose):
    if not isinstance(pose, (tuple, list)) or len(pose) < 7:
        raise RuntimeError(f"invalid chassis odometry pose: {pose!r}")
    values = [float(value) for value in pose[:7]]
    if not all(math.isfinite(value) for value in values):
        raise RuntimeError(f"non-finite chassis odometry pose: {pose!r}")
    qw, qx, qy, qz = values[3:7]
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if not 0.95 <= norm <= 1.05:
        raise RuntimeError(f"invalid odometry quaternion norm: {norm:.4f}")
    qw, qx, qy, qz = (value / norm for value in (qw, qx, qy, qz))
    return math.atan2(2 * (qw * qz + qx * qy),
                      1 - 2 * (qy * qy + qz * qz))


def read_odom(robot):
    result = robot.get_chassis_odom()
    if not isinstance(result, (tuple, list)) or len(result) < 2 or not result[0]:
        raise RuntimeError(f"chassis odometry unavailable: {result!r}")
    pose = [float(value) for value in result[1][:7]]
    if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
        raise RuntimeError(f"invalid chassis odometry pose: {pose!r}")
    return pose


def command_velocity(robot, linear, angular):
    result = robot.set_chassis_velocity(float(linear), float(angular))
    if isinstance(result, (tuple, list)):
        if not result or not result[0]:
            raise RuntimeError(f"chassis velocity command rejected: {result!r}")
    elif not result:
        raise RuntimeError("chassis velocity command rejected")


def rotate_to(robot, target_yaw, label, *, fine=False, timeout_s=15.0,
              max_angular_rad_s=MAX_ANGULAR_RAD_S,
              slow_angular_rad_s=None, stable_samples=1):
    deadline = time.monotonic() + timeout_s
    tolerance = math.radians(.5) if fine else TURN_TOLERANCE_RAD
    minimum = .025 if fine else MIN_ANGULAR_RAD_S
    if (max_angular_rad_s <= 0.0
            or (slow_angular_rad_s is not None and slow_angular_rad_s <= 0.0)):
        raise ValueError("angular speed limits must be positive")
    stable_samples = max(1, int(stable_samples))
    stable = 0
    while True:
        pose = read_odom(robot)
        error = wrapped(target_yaw - pose_yaw(pose))
        if abs(error) <= tolerance:
            # Do not return on the first in-tolerance sample.  A velocity
            # command can still be in flight on the X86 bridge, and the
            # chassis can coast after the first zero command.  Keep the
            # chassis enabled, send zero repeatedly, and require consecutive
            # stable feedback samples; if it crosses the target, the normal
            # signed correction below takes over.
            command_velocity(robot, 0.0, 0.0)
            stable += 1
            if stable >= stable_samples:
                return pose
            time.sleep(PERIOD_S)
            continue
        stable = 0
        if time.monotonic() >= deadline:
            # Do not leave the last angular command active while the caller
            # handles the timeout.  The X86 bridge can deliver one or more
            # queued velocity packets after this loop exits.
            try:
                command_velocity(robot, 0.0, 0.0)
            except Exception:
                pass
            raise TimeoutError(f"{label} timed out with {math.degrees(error):.2f} deg remaining")
        turn_limit = max_angular_rad_s
        if slow_angular_rad_s is not None and abs(error) <= FIXED_TURN_SLOW_ERROR_RAD:
            turn_limit = min(turn_limit, slow_angular_rad_s)
        magnitude = min(turn_limit, max(minimum, abs(error) * 0.7))
        command_velocity(robot, 0.0, math.copysign(magnitude, error))
        time.sleep(PERIOD_S)


def move_forward(robot, start_pose):
    start_x, start_y = start_pose[:2]
    heading = pose_yaw(start_pose)
    deadline = time.monotonic() + 12.0
    while True:
        pose = read_odom(robot)
        dx, dy = pose[0] - start_x, pose[1] - start_y
        forward = dx * math.cos(heading) + dy * math.sin(heading)
        lateral = -dx * math.sin(heading) + dy * math.cos(heading)
        if lateral > 0.04 or lateral < -0.04 or forward < -0.02:
            raise RuntimeError(f"unexpected chassis drift: forward={forward:.3f}m lateral={lateral:.3f}m")
        remaining = DISTANCE_M - forward
        if remaining <= DISTANCE_TOLERANCE_M:
            command_velocity(robot, 0.0, 0.0)
            return pose
        if time.monotonic() >= deadline:
            raise TimeoutError(f"forward move timed out at {forward:.3f}/{DISTANCE_M:.3f} m")
        speed = min(LINEAR_SPEED_M_S,
                    max(MIN_LINEAR_SPEED_M_S, remaining / 0.5))
        command_velocity(robot, speed, 0.0)
        time.sleep(PERIOD_S)


def motion_errors(start, final):
    start_yaw = pose_yaw(start)
    expected_dx = DISTANCE_M * math.cos(start_yaw - TURN_RAD)
    expected_dy = DISTANCE_M * math.sin(start_yaw - TURN_RAD)
    dx, dy = final[0] - start[0], final[1] - start[1]
    position_error = math.hypot(dx - expected_dx, dy - expected_dy)
    heading_error = abs(wrapped(pose_yaw(final) - start_yaw))
    return position_error, heading_error


def verify_motion(start, final):
    position_error, heading_error = motion_errors(start, final)
    if position_error > FINAL_POSITION_TOLERANCE_M:
        raise RuntimeError(f"final odometry error: position={position_error:.3f}m "
                           f"heading={math.degrees(heading_error):.2f}deg")
    return position_error, heading_error


def verify_stowed(robot):
    joints = require_state(robot.get_robot_joint_state(), "joint state")
    if len(joints[0]) < 19:
        raise RuntimeError("RobotLib returned fewer than 19 joints")
    current = [float(value) for value in joints[0][:19]]
    if not all(math.isfinite(value) for value in current):
        raise RuntimeError("non-finite robot joint feedback")
    errors = [abs(a - b) for a, b in zip(current, STOW_FULL)]
    error = max(errors)
    body_error = max(errors[:3] + errors[5:])
    head_error = max(errors[3:5])
    head_tolerance = float(os.environ.get('STOW_HEAD_READBACK_TOLERANCE_RAD', '0.35'))
    if body_error > 0.035 or head_error > head_tolerance:
        raise RuntimeError(f"robot is outside fixed travel stow; max joint error={error:.4f}rad")
    if head_error > 0.035:
        print(f"fixed travel stow: head-only readback lag {head_error:.4f}rad; "
              "body stow verified", flush=True)
    estop = require_state(robot.get_emergency_stop_state(), "emergency stop")
    if int(estop[0]) != 0:
        raise RuntimeError("emergency stop is active")
    collision = robot.get_collision_status([float(value) for value in joints[0][:19]])
    if (isinstance(collision, (tuple, list)) and len(collision) >= 2
            and not collision[0] and int(collision[1]) == 0):
        switch = getattr(robot, "get_joint_collision_detection_switch_enable", None)
        switch_state = switch() if callable(switch) else None
        if not (isinstance(switch_state, (tuple, list)) and len(switch_state) >= 2
                and switch_state[0] and not bool(switch_state[1])):
            raise RuntimeError(f"collision state query unavailable: {collision!r}")
    elif int(require_state(collision, "collision query")[0]) != 0:
        raise RuntimeError(f"robot is in collision: {collision!r}")
    navigation = require_state(robot.get_navigation_status(), "navigation status")
    if bool(navigation[0]):
        raise RuntimeError(f"navigation is active: {navigation!r}")
    return error


def wait_state(robot, method_name, expected):
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        values = require_state(getattr(robot, method_name)(), method_name)
        if bool(values[0]) is expected:
            return
        time.sleep(0.1)
    raise TimeoutError(f"{method_name} did not become {expected}")


def prepare_chassis(robot, power_settle_s=0.2):
    if not robot.set_robot_power_on(True):
        raise RuntimeError("robot power-on request rejected")
    time.sleep(power_settle_s)
    brake = require_state(robot.get_chassis_brake_on(), "chassis brake")
    enabled = require_state(robot.get_chassis_enable(), "chassis enable")
    if not bool(brake[0]) or bool(enabled[0]):
        raise RuntimeError(f"chassis must start disabled and braked: brake={brake}, enable={enabled}")
    if not robot.set_chassis_brake_on(False):
        raise RuntimeError(f"chassis brake release rejected; brake={robot.get_chassis_brake_on()!r}, "
                           f"enable={robot.get_chassis_enable()!r}, estop={robot.get_emergency_stop_state()!r}")
    wait_state(robot, "get_chassis_brake_on", False)
    if not robot.set_chassis_enable(True):
        raise RuntimeError("chassis enable rejected")
    wait_state(robot, "get_chassis_enable", True)


def stop_and_brake(robot):
    failures = []
    try:
        command_velocity(robot, 0.0, 0.0)
    except Exception as exc:
        failures.append(f"zero velocity: {exc}")
    for setter, getter, expected in (
        ("set_chassis_enable", "get_chassis_enable", False),
        ("set_chassis_brake_on", "get_chassis_brake_on", True),
    ):
        try:
            if not getattr(robot, setter)(expected):
                raise RuntimeError(f"{setter} request rejected during stop")
            wait_state(robot, getter, expected)
        except Exception as exc:
            failures.append(str(exc))
    if failures:
        raise RuntimeError("chassis stop/brake failed: " + "; ".join(failures))


def read_stopped_odom(robot):
    """Use stopped encoder feedback, rather than an immediate braking sample.

    Briefly look for a stable pair of measurements. No extra motion or hard
    gate is introduced if odometry remains noisy; the latest pose still goes
    after the standalone turn controller has completed.
    """
    previous = read_odom(robot)
    stable = 0
    for _ in range(10):
        time.sleep(PERIOD_S)
        current = read_odom(robot)
        if (math.hypot(current[0]-previous[0], current[1]-previous[1]) <= .0005
                and abs(wrapped(pose_yaw(current)-pose_yaw(previous))) <= math.radians(.1)):
            stable += 1
            if stable >= 2:
                return current
        else:
            stable = 0
        previous = current
    return previous


def run_motion_sequence(robot):
    import row_transition_remote as row_motion

    stow_error = verify_stowed(robot)
    start = read_odom(robot)
    start_yaw = pose_yaw(start)
    right_turn_timeout = None
    heading_restore_timeout = None
    try:
        prepare_chassis(robot)
        print(
            "turning right route 90 deg; compensated odometry target={:.1f}deg".format(
                math.degrees(TURN_RAD)
            ),
            flush=True,
        )
        # Match the standalone turn worker: 1.5 degree endpoint tolerance
        # plus four stable feedback samples. The automatic bridge previously
        # used the 0.5 degree ``fine`` loop and timed out after the physical
        # base was already at the tested endpoint.
        try:
            turned, right_turn_timeout = row_motion.rotate_relative_recoverable(
                robot, -TURN_RAD, "right turn",
                wrapped(start_yaw - TURN_RAD))
            if right_turn_timeout:
                print(f'Right turn used bounded recovery: {right_turn_timeout}',
                      flush=True)
        except TimeoutError as exc:
            # The shared turn helper already made its bounded recovery attempt.
            # Match the standalone test: stop and record the endpoint without
            # issuing a second corrective turn, then continue the transfer.
            right_turn_timeout = str(exc)
            try:
                command_velocity(robot, 0.0, 0.0)
            except Exception as stop_error:
                right_turn_timeout += f'; timeout zero command failed: {stop_error}'
            turned = read_odom(robot)
            measured_error = wrapped(wrapped(start_yaw - TURN_RAD) - pose_yaw(turned))
            print(f'Right turn timeout pose: measured_yaw={math.degrees(pose_yaw(turned)):.2f}deg; '
                  f'target_yaw={math.degrees(wrapped(start_yaw - TURN_RAD)):.2f}deg; '
                  f'residual={math.degrees(measured_error):.2f}deg', flush=True)
            print(f'Right turn did not converge: {exc}; continuing after '
                  'a stopped-pose read, then moving forward 47.5 cm.', flush=True)
        # Standalone calibration brakes and reads the settled pose before it
        # reports a turn. Match that boundary here before forward translation.
        stop_and_brake(robot)
        turned = read_stopped_odom(robot)
        print('right turn stopped endpoint: target={:.2f}deg actual={:.2f}deg error={:.2f}deg'.format(
            math.degrees(wrapped(start_yaw - TURN_RAD)),
            math.degrees(pose_yaw(turned)),
            math.degrees(wrapped(wrapped(start_yaw - TURN_RAD) - pose_yaw(turned)))),
              flush=True)
        print("moving forward 0.475 m", flush=True)
        prepare_chassis(robot)
        move_forward(robot, turned)
        stop_and_brake(robot)
        moved = read_stopped_odom(robot)
        prepare_chassis(robot)
        print("turning left to restore original heading", flush=True)
        try:
            restore_target = wrapped(pose_yaw(moved) + TURN_RAD)
            _, heading_restore_timeout = row_motion.rotate_relative_recoverable(
                robot, TURN_RAD, "heading restore", restore_target)
            if heading_restore_timeout:
                print(f'Heading restore used bounded recovery: '
                      f'{heading_restore_timeout}', flush=True)
        except TimeoutError as exc:
            heading_restore_timeout = str(exc)
            print(f'Heading restore did not converge: {exc}; recording the '
                  'stopped endpoint and continuing.', flush=True)
    finally:
        stop_and_brake(robot)
    # Judge the actual stopped/braked pose, not the last pose before stopping.
    final = read_stopped_odom(robot)
    heading_corrections = 0
    correction_feedback = []
    try:
        position_error, heading_error = verify_motion(start, final)
    except Exception as exc:
        # Keep the actual original target and completed transfer evidence,
        # rather than losing them when the final acceptance raises.
        print('JSONSTART'+json.dumps({
            'status': 'failed', 'motion_performed': True,
            'translation_complete': True, 'start_odom': start,
            'final_odom': final, 'forward_distance_m': DISTANCE_M,
            'heading_corrections': heading_corrections,
            'error': str(exc)})+'JSONEND', flush=True)
        raise
    brake_final = require_state(robot.get_chassis_brake_on(), "final brake")
    enabled_final = require_state(robot.get_chassis_enable(), "final chassis enable")
    if not bool(brake_final[0]) or bool(enabled_final[0]):
        raise RuntimeError(f"unsafe final chassis state: brake={brake_final}, enable={enabled_final}")
    report = {
        "status": "success",
        "motion_performed": True,
        "start_odom": start,
        "final_odom": final,
        "stow_joint_error_rad": stow_error,
        "forward_distance_m": DISTANCE_M,
        "position_error_m": position_error,
        "heading_error_deg": math.degrees(heading_error),
        "right_turn_timeout": right_turn_timeout,
        "heading_restore_timeout": heading_restore_timeout,
        "heading_corrections": heading_corrections,
        "heading_correction_feedback": correction_feedback,
        "heading_refinement_target_met": heading_error <= HEADING_REFINEMENT_TARGET_RAD,
        "accepted_position_tolerance_m": FINAL_POSITION_TOLERANCE_M,
        "heading_refinement_target_deg": math.degrees(HEADING_REFINEMENT_TARGET_RAD),
        "heading_residual_policy": "record_stopped_pose_without_post_turn_correction",
        "chassis_brake_final": list(brake_final),
    }
    if heading_error > HEADING_REFINEMENT_TARGET_RAD:
        print(f'Chassis transfer accepted: stopped heading residual '
              f'{math.degrees(heading_error):.2f}deg recorded after the '
              'standalone turn controller; continuing with fresh six-view capture.', flush=True)
    print("JSONSTART" + json.dumps(report) + "JSONEND", flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirm", required=True)
    args = parser.parse_args()
    if args.confirm != CONFIRM:
        raise SystemExit(f"required: --confirm {CONFIRM}")
    sys.path.insert(0, RUNTIME)
    from RobotLib import Robot

    robot = Robot(CONTROLLER, "", "")
    time.sleep(2.0)
    run_motion_sequence(robot)


if __name__ == "__main__":
    main()
