#!/usr/bin/env python3
"""Run one standalone in-place chassis turn and report the stopped pose.

This worker deliberately performs no translation and never runs a row or plant
transition.  It is intended to validate the X86 chassis velocity loop before a
full automatic route is allowed to use a 90 or 180 degree turn.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

import fixed_next_plant_remote as motion
import row_transition_remote as row


CONFIRM = "FIXED_TURN_STANDALONE"
STANDALONE_TURN_90_RAD = math.radians(86.0)
ACTIONS = {
    "turn-right-90": -STANDALONE_TURN_90_RAD,
    "turn-left-90": motion.TURN_RAD,
    "turn-right-180": -row.ROW_TURN_RIGHT_RAD,
    "turn-left-180": row.ROW_TURN_LEFT_RAD,
}
REPORT_TOLERANCE_RAD = math.radians(3.0)


def run_standalone_turn(robot, action):
    if action not in ACTIONS:
        raise ValueError(f"unknown standalone turn: {action}")

    # The same travel-stow gate used by row transitions prevents a turn test
    # from starting with an extended arm or an active navigation command.
    stow_error = motion.verify_stowed(robot)
    start = motion.read_odom(robot)
    start_yaw = motion.pose_yaw(start)
    angle = ACTIONS[action]
    target_yaw = motion.wrapped(start_yaw + angle)
    turn_timeout = None
    execution_error = None
    stop_error = None

    try:
        motion.prepare_chassis(robot)
        print(
            "standalone turn: action={} start={:.2f}deg target={:.2f}deg "
            "angle={:.2f}deg".format(
                action,
                math.degrees(start_yaw),
                math.degrees(target_yaw),
                math.degrees(angle),
            ),
            flush=True,
        )
        try:
            # Accumulated odometry preserves the requested sign across the
            # +/-pi wrap.  The helper uses the low-speed, four-sample stable
            # endpoint controller and bounded timeout recovery already used by
            # row transitions.
            _turned, turn_timeout = row.rotate_relative_recoverable(
                robot, angle, action, target_yaw
            )
        except TimeoutError as exc:
            turn_timeout = str(exc)
            execution_error = str(exc)
        except Exception as exc:  # retain final stopped pose for diagnosis
            execution_error = str(exc)
    except Exception as exc:
        execution_error = str(exc)
    finally:
        try:
            motion.stop_and_brake(robot)
        except Exception as exc:
            stop_error = str(exc)

    final = motion.read_stopped_odom(robot)
    final_yaw = motion.pose_yaw(final)
    signed_travel = motion.wrapped(final_yaw - start_yaw)
    heading_error = abs(motion.wrapped(target_yaw - final_yaw))
    brake = motion.require_state(robot.get_chassis_brake_on(), "final brake")
    enabled = motion.require_state(robot.get_chassis_enable(), "final chassis enable")
    safe_stop = bool(brake[0]) and not bool(enabled[0]) and stop_error is None
    heading_ok = heading_error <= REPORT_TOLERANCE_RAD
    if safe_stop and execution_error is None and not heading_ok:
        print(
            "WARNING: stopped safely, but heading residual is {:.2f}deg "
            "(limit 3.00deg).".format(math.degrees(heading_error)),
            flush=True,
        )
    report = {
        "status": (
            "pass" if safe_stop and execution_error is None and heading_ok
            else "heading_out_of_tolerance"
            if safe_stop and execution_error is None
            else "failed"
        ),
        "action": action,
        "motion_performed": execution_error is None or turn_timeout is not None,
        "start_odom": start,
        "final_odom": final,
        "start_yaw_deg": math.degrees(start_yaw),
        "target_yaw_deg": math.degrees(target_yaw),
        "final_yaw_deg": math.degrees(final_yaw),
        "commanded_angle_deg": math.degrees(angle),
        "measured_signed_travel_deg": math.degrees(signed_travel),
        "heading_error_deg": math.degrees(heading_error),
        "within_3deg": heading_ok,
        "stow_joint_error_rad": stow_error,
        "turn_timeout": turn_timeout,
        "execution_error": execution_error,
        "stop_error": stop_error,
        "chassis_brake_final": list(brake),
        "chassis_enable_final": list(enabled),
    }
    print("JSONSTART" + json.dumps(report) + "JSONEND", flush=True)
    if not safe_stop:
        raise RuntimeError("standalone turn did not finish in a braked disabled state")
    if execution_error is not None:
        raise RuntimeError("standalone turn failed: " + execution_error)
    if not heading_ok:
        raise RuntimeError(
            "standalone turn heading is outside 3deg tolerance: "
            f"{math.degrees(heading_error):.2f}deg"
        )
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=tuple(ACTIONS))
    parser.add_argument("--confirm", required=True)
    args = parser.parse_args()
    if args.confirm != CONFIRM:
        parser.error(f"required --confirm {CONFIRM}")

    sys.path.insert(0, motion.RUNTIME)
    from RobotLib import Robot

    robot = Robot(motion.CONTROLLER, "", "")
    time.sleep(2.0)
    run_standalone_turn(robot, args.action)


if __name__ == "__main__":
    main()
