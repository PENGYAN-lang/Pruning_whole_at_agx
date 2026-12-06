"""Experimental discrete knee/hip/yaw postures and complete arm goals.

No controller initialization or motion commands. Cached full-body goals are
model/runtime-query results; they are never labelled executed trajectories.
Every use repeats current target FK, joint limits and geometric queries.
"""
from __future__ import annotations

import hashlib
import fcntl
import itertools
import json
import math
import os
from pathlib import Path
import time
import tempfile
from functools import lru_cache
import xml.etree.ElementTree as ET

ACTIVE = [0, 1, 2] + list(range(5, 19))
ARMS = {"left": (1, list(range(5, 12))), "right": (2, list(range(12, 19)))}
HERE = Path(__file__).resolve().parent


@lru_cache(maxsize=16)
def _arm_reach_bound(model_xml, side):
    """Triangle-inequality upper bound from arm base to wrist-roll flange.

    Revolute joints only rotate each fixed translation. Their lengths can
    therefore be summed for a conservative reach bound, independent of joint
    limits or orientation. Unknown/prismatic chains deliberately return None.
    Key by file contents: equal-size edits can share a filesystem timestamp.
    """
    root = ET.fromstring(model_xml)
    parents = {j.find('child').get('link'): j for j in root.findall('joint')}
    prefix = 'l' if side == 'left' else 'r'
    base, child = f'link_{prefix}0_arm_base', f'link_{prefix}7_wrist_roll'
    reach, seen = 0., set()
    while child != base:
        if child in seen or child not in parents:
            return None
        seen.add(child)
        joint = parents[child]
        if joint.get('type') not in ('fixed', 'revolute', 'continuous'):
            return None
        origin = joint.find('origin')
        xyz = [float(v) for v in (
            origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            return None
        reach += math.sqrt(sum(v*v for v in xyz))
        child = joint.find('parent').get('link')
    return reach if reach > 0 else None


def outside_arm_reach(planner, side, flange_in_arm):
    """Skip only targets provably beyond the configured arm's total length."""
    if os.environ.get('MOTION_IK_REACH_PREFILTER', '1').strip().lower() in ('0', 'false', 'no'):
        return False
    path = getattr(planner, 'WHOLE_BODY_URDF_PATH', None)
    if not path:
        return False
    try:
        reach = _arm_reach_bound(Path(path).read_bytes(), side)
        distance = math.sqrt(sum(float(v)**2 for v in flange_in_arm[:3]))
        # Add 20 mm beyond the mathematical upper bound, so small model,
        # controller and allowed FK differences cannot prune a boundary pose.
        return reach is not None and distance > reach + .020
    except (OSError, ValueError, TypeError, AttributeError, ET.ParseError):
        return False


def _candidate_envelope(expanded=False):
    """Return the bounded waist envelope for one search pass.

    The normal pass is deliberately small because it is the latency-critical
    path used by every move.  A failed normal pass may opt into the expanded
    envelope below.  The expanded values remain far inside the RobotLib joint
    limits; collision, FK, and trajectory checks still decide every goal.
    """
    if expanded:
        yaw_name = "MOTION_TRUNK_EXPANDED_YAW_DELTA_MAX"
        yaw_default = math.radians(45.0)
        knee_name = "MOTION_TRUNK_EXPANDED_KNEE_MIN_DEG"
        knee_default = -28.0
        hip_name = "MOTION_TRUNK_EXPANDED_HIP_MAX_DEG"
        hip_default = 44.0
    else:
        yaw_name = "MOTION_TRUNK_YAW_DELTA_MAX"
        yaw_default = math.radians(30.0)
        knee_name = "MOTION_TRUNK_KNEE_MIN_DEG"
        knee_default = -22.0
        hip_name = "MOTION_TRUNK_HIP_MAX_DEG"
        hip_default = 35.0
    yaw_delta = float(os.environ.get(yaw_name, str(yaw_default)))
    if not math.isfinite(yaw_delta) or yaw_delta < 0:
        raise ValueError(f"{yaw_name} must be finite and non-negative")
    knee_min = math.radians(float(os.environ.get(knee_name, str(knee_default))))
    hip_max = math.radians(float(os.environ.get(hip_name, str(hip_default))))
    if not all(math.isfinite(value) for value in (knee_min, hip_max)):
        raise ValueError(f"{knee_name}/{hip_name} must be finite")
    return knee_min, hip_max, yaw_delta


def within_candidate_envelope(q, start, expanded=False):
    """A bounded search envelope, not a prediction of the robot's balance."""
    knee_min, hip_max, yaw_delta = _candidate_envelope(expanded)
    if abs(q[2] - start[2]) > yaw_delta + 1e-6:
        return False
    if max(abs(q[i] - start[i]) for i in range(2)) < 1e-6:
        return True
    forward = (
        knee_min - 1e-6 <= q[0] <= 1e-6
        and -1e-6 <= q[1] <= hip_max + 1e-6
    )
    if not expanded:
        return forward and abs(q[2] - start[2]) <= yaw_delta + 1e-6
    # High camera targets can require the mirrored knee/hip posture.  It is
    # still bounded by the same magnitudes and the live joint limits; this is
    # a candidate-bank expansion, not a whole-body fallback.
    mirrored = (
        -knee_min - 1e-6 >= q[0] >= -1e-6
        and -hip_max - 1e-6 <= q[1] <= 1e-6
    )
    return (forward or mirrored) and abs(q[2] - start[2]) <= yaw_delta + 1e-6


def limits19(robot):
    result = robot.get_robot_joint_limit()
    if not isinstance(result, tuple) or len(result) < 3 or not result[0] or min(len(result[1]), len(result[2])) < 19:
        raise RuntimeError("complete joint limits unavailable for trunk candidates")
    return list(result[1][:19]), list(result[2][:19])


def backward_bend_candidate_ok(q, start, weight, expanded=False):
    """Conservative paired knee/hip heuristic, not a COM/stability proof.

    Keep the measured current posture. Changed postures bend the knee back
    while leaning the hip forward, with tighter compensation than the legacy
    whole-body search constraint. All still require limits/FK/path checks.
    """
    if max(abs(q[i] - start[i]) for i in range(2)) < 1e-6:
        return True
    forward = q[0] <= 1e-6 and q[1] >= -1e-6
    if forward:
        return q[1] + weight * q[0] <= 0.10 + 1e-6
    if expanded and q[0] >= -1e-6 and q[1] <= 1e-6:
        # Mirrored high-target postures use a stricter combined waist/leg
        # bound than the ordinary bank.  This keeps the added reach coverage
        # conservative; collision/FK/trajectory checks still run afterward.
        mirrored_limit = float(os.environ.get(
            "MOTION_TRUNK_MIRRORED_WAIST_LEG_LIMIT", "0.32"))
        if not math.isfinite(mirrored_limit) or mirrored_limit <= 0:
            raise ValueError("MOTION_TRUNK_MIRRORED_WAIST_LEG_LIMIT must be positive and finite")
        return q[1] + weight * q[0] <= mirrored_limit + 1e-6
    return False


def reference_postures(start, expanded=False):
    """Return paired, bounded knee/hip postures with nearby yaw variants.

    Historical cache rows are planning seeds, not validated stable states.
    Keep the candidate envelope around the authored stow and engineer pose;
    avoid treating the model's full joint limits as safe leaning targets.
    """
    anchors_deg = (
        ("engineer_minus10_plus20", -10.0, 20.0),
        ("fixed_stow_knee_hip", -12.87, 26.02),
        ("forward_minus15_plus30", -15.0, 30.0),
        ("forward_minus18_plus33", -18.0, 33.0),
        ("forward_minus22_plus35", -22.0, 35.0),
    )
    yaw_offsets = (0.0, -15.0, 15.0, -30.0, 30.0)
    if expanded:
        # These extra knee/hip choices are only evaluated after the compact
        # 30-row bank is exhausted.  The additional yaw variants keep waist
        # rotation available for high targets without invoking whole-body IK.
        anchors_deg += (
            ("expanded_minus24_plus38", -24.0, 38.0),
            ("expanded_minus26_plus41", -26.0, 41.0),
            ("expanded_minus28_plus44", -28.0, 44.0),
            # Mirrored knee/hip postures are needed by high camera/grasp
            # targets; their yaw variants are searched only after compact
            # candidates fail.
            ("expanded_plus18_minus24", 18.0, -24.0),
            ("expanded_plus22_minus28", 22.0, -28.0),
            ("expanded_plus26_minus34", 26.0, -34.0),
        )
    rows = []
    for label, knee, hip in anchors_deg:
        for yaw_delta in yaw_offsets:
            name = f"reference_{label}_yaw_{yaw_delta:+g}deg"
            rows.append((name, [
                math.radians(knee),
                math.radians(hip),
                start[2] + math.radians(yaw_delta),
            ]))
        if expanded and label.startswith("expanded_"):
            for yaw_delta in (-45.0, 45.0):
                rows.append((f"reference_{label}_yaw_{yaw_delta:+g}deg", [
                    math.radians(knee),
                    math.radians(hip),
                    start[2] + math.radians(yaw_delta),
                ]))
    if expanded and os.environ.get("LAB_FOUR_VIEW_TRUNK_EXPANSION") == "1":
        for knee, hip in ((-25, 40), (-27, 43), (-28, 42), (19, -25), (24, -32), (28, -39)):
            for yaw in (0, -15, 15, -30, 30, -37.5, 37.5):
                rows.append((f"lab_{knee:+d}_{hip:+d}_{yaw:+g}",
                             [math.radians(knee), math.radians(hip),
                              start[2] + math.radians(yaw)]))
    return rows


def postures(start, limits, weight=2., combined_limit=0.4, expanded=False):
    source = Path(os.environ.get("MOTION_TRUNK_LIBRARY", str(HERE / "trunk_posture_library.json")))
    data = json.loads(source.read_text())
    rows = [("current", list(start[:3]))]
    rows += reference_postures(start, expanded=expanded)
    rows += [(row.get("label", "history"), row["joints_rad"]) for row in data["postures"]]
    # Interpolate the observed knee/hip envelope; coupled samples, not
    # independent extreme knee and hip values combined by accident.
    historical = [row["joints_rad"] for row in data["postures"]]
    if historical:
        shallow = min(historical, key=lambda q: q[1])
        deep = max(historical, key=lambda q: q[1])
        for step in range(1, 8):
            r = step / 8
            rows.append((f"interpolated_{step}", [(1-r)*a+r*b for a,b in zip(shallow,deep)]))
    count_name = "MOTION_TRUNK_EXPANDED_MAX_CANDIDATES" if expanded else "MOTION_TRUNK_MAX_CANDIDATES"
    count_default = "64" if expanded else "30"
    count = int(os.environ.get(count_name, count_default))
    if count < 1:
        raise ValueError(f"{count_name} must be positive")
    low, high = limits
    _, _, yaw_delta = _candidate_envelope(expanded)
    unique, seen = [], set()
    for label, values in rows:
        q = [float(v) for v in values]
        if len(q) != 3 or not all(math.isfinite(v) for v in q):
            raise ValueError("invalid trunk library row")
        if abs(q[2] - start[2]) > yaw_delta:
            q[2] = start[2]
            label += "_current_yaw"
        # Keep unvalidated historical seeds inside the explicit forward-lean
        # envelope used by this experimental planner.
        if not within_candidate_envelope(q, start, expanded=expanded):
            continue
        if not all(low[i] <= q[i] <= high[i] for i in range(3)):
            continue
        if q[1] + weight * q[0] >= combined_limit:
            continue
        if not backward_bend_candidate_ok(q, start, weight, expanded=expanded):
            continue
        key = tuple(round(v, 4) for v in q)
        if key in seen:
            continue
        seen.add(key)
        unique.append((label, q))
    # Keep current first, then small forward adjustments before shallower ones.
    def priority(row):
        return (row[0] != "current", row[1][1] < start[1] - 1e-6,
                max(abs(row[1][i]-start[i]) for i in range(3)))
    unique.sort(key=priority)
    if len(unique) > count and count > 2:
        # Keep explicit paired references, then distribute remaining slots
        # through the bounded historical envelope.
        anchors = [row for row in unique if row[0] == "current" or row[0].startswith("reference_")]
        rest = [row for row in unique if row not in anchors]
        slots = count - len(anchors)
        if slots > 0 and rest:
            rest = sorted(rest, key=lambda row: (row[1][1], row[1][0]))
            if slots >= len(rest):
                selected = rest
            elif slots == 1:
                selected = [rest[-1]]
            else:
                selected = [rest[round(i * (len(rest)-1) / (slots-1))]
                            for i in range(slots)]
        else:
            selected = []
        unique = anchors + selected
        unique.sort(key=priority)
    return unique[:count]


def arm_branches(planner, robot, start, state, side, target, limits, expanded=False):
    prepared = _prepare_arm_problem(
        planner, robot, start, state, side, target, limits, expanded)
    if prepared is None:
        return []
    key, request, cache = prepared
    stats = _search_stats(planner)
    if key in cache:
        stats["arm_cache_hits"] += 1
        return [list(branch) for branch in cache[key]]
    query_started = time.monotonic()
    result = _run_arm_problem(robot, request)
    stats['arm_ik_seconds'] = stats.get('arm_ik_seconds', 0.) + time.monotonic() - query_started
    stats['arm_ik_batches'] = stats.get('arm_ik_batches', 0) + 1
    stats['arm_ik_rpc_batches'] = stats.get('arm_ik_rpc_batches', 0) + 1
    stats['arm_ik_calls'] += result['ik_calls']
    cache[key] = tuple(tuple(branch) for branch in result['branches'])
    return result['branches']


def _search_stats(planner):
    stats = getattr(planner, '_TRUNK_SEARCH_STATS', None)
    if stats is None:
        stats = planner._TRUNK_SEARCH_STATS = {
            'arm_ik_calls': 0, 'arm_ik_batches': 0,
            'arm_ik_rpc_batches': 0, 'arm_cache_hits': 0,
            'arm_ik_problem_coalesced': 0, 'goal_checks': 0}
    return stats


def _prepare_arm_problem(planner, robot, start, state, side, target, limits,
                         expanded=False):
    arm, indices = ARMS[side]
    # Different camera-pose pairs revisit the same complete reference/state.
    # Reuse only this deterministic FK result within the current process.
    transforms = getattr(planner, '_TRUNK_TF_CACHE', None)
    if transforms is None:
        transforms = planner._TRUNK_TF_CACHE = {}
    transform_key = (id(robot), side, tuple(start), tuple(state))
    if transform_key not in transforms:
        transforms[transform_key] = planner.base_to_arm_transform_for_state(
            robot, start, side, state)
    base_to_arm = transforms[transform_key]
    flange_arm = planner.robot_pose_to_arm_pose(base_to_arm, target)
    if outside_arm_reach(planner, side, flange_arm):
        stats = _search_stats(planner)
        stats['arm_reach_rejects'] = stats.get('arm_reach_rejects', 0) + 1
        return None
    # Business targets remain wrist-roll flanges. RobotLib's read-only native
    # IK endpoint accepts the active-TCP representation, so this local
    # conversion is only an API-frame adapter; it does not alter the camera
    # candidate or GraspGenX flange target.
    profile = planner.active_tcp_profile(robot, arm)
    tcp_target = target
    if not planner.is_zero_tcp_profile(profile):
        tcp_target = planner.compose_poses(target, planner.tcp_profile_to_flange_to_tcp_pose(profile))
    target_arm = planner.robot_pose_to_arm_pose(base_to_arm, tcp_target)
    nominal = [state[i] for i in indices]
    lower = [limits[0][i] for i in indices]
    upper = [limits[1][i] for i in indices]
    seeds = _arm_seed_vectors(nominal, lower, upper, expanded=expanded)
    branch_name = "MOTION_ARM_BRANCHES_EXPANDED" if expanded else "MOTION_ARM_BRANCHES"
    # The expanded pass is a bounded recovery search.  Six arm branches keep
    # the useful alternate IK solutions while avoiding two extra pair checks
    # for every expanded trunk candidate.  Override with
    # MOTION_ARM_BRANCHES_EXPANDED=8 when maximum coverage is preferred.
    branch_default = "6" if expanded else "3"
    maximum = int(os.environ.get(branch_name, branch_default))
    if maximum < 1:
        raise ValueError(f"{branch_name} must be positive")
    # Per-process memoization only: keep the exact IK target, seeds, limits
    # and branch budget in the key. A different trunk/TCP/target cannot reuse
    # these results, and every assembled goal is still FK/collision checked.
    cache = getattr(planner, "_TRUNK_ARM_BRANCH_CACHE", None)
    if cache is None:
        cache = planner._TRUNK_ARM_BRANCH_CACHE = {}
    key = (arm, tuple(target_arm), tuple(tuple(seed) for seed in seeds),
           tuple(limits[0][i] for i in indices),
           tuple(limits[1][i] for i in indices), maximum, expanded)
    return key, (arm, target_arm, seeds, lower, upper, maximum), cache


def _arm_seed_vectors(nominal, lower, upper, expanded=False):
    seed_joints = (1, 3, 5) if not expanded else tuple(range(7))
    seed_delta = 0.35 if not expanded else float(
        os.environ.get('MOTION_ARM_EXPANDED_SEED_DELTA', '0.70'))
    if not math.isfinite(seed_delta) or seed_delta <= 0:
        raise ValueError('MOTION_ARM_EXPANDED_SEED_DELTA must be positive and finite')
    seeds = [list(nominal)]
    seen = {tuple(round(value, 8) for value in nominal)}
    for joint in seed_joints:
        for delta in (-seed_delta, seed_delta):
            seed = list(nominal)
            seed[joint] += delta
            seed = [min(hi, max(lo, value))
                    for value, lo, hi in zip(seed, lower, upper)]
            key = tuple(round(value, 8) for value in seed)
            if key not in seen:
                seen.add(key)
                seeds.append(seed)
    return seeds


def _run_arm_problem(robot, request):
    batch = getattr(robot, 'get_arm_ik_branches', None)
    if callable(batch):
        return batch(*request)
    from x86_robotlib_server import arm_ik_branches
    return arm_ik_branches(robot, *request)


def arm_branches_batch(planner, robot, start, states, side, target, limits,
                       expanded=False):
    """Resolve a small ordered group of trunk poses with one wired RPC."""
    prepared_rows = []
    pending_by_key = {}
    results = [[] for _ in states]
    stats = _search_stats(planner)
    for index, state in enumerate(states):
        prepared = _prepare_arm_problem(
            planner, robot, start, state, side, target, limits, expanded)
        if prepared is None:
            continue
        key, request, cache = prepared
        if key in cache:
            stats['arm_cache_hits'] += 1
            results[index] = [list(branch) for branch in cache[key]]
        elif key in pending_by_key:
            stats['arm_ik_problem_coalesced'] += 1
            pending_by_key[key][1].append(index)
        else:
            pending_by_key[key] = [len(prepared_rows), [index]]
            prepared_rows.append((key, request, cache))
    if not prepared_rows:
        return results

    grouped = getattr(robot, 'get_arm_ik_branches_batch', None)
    query_started = time.monotonic()
    if callable(grouped):
        solved = grouped([row[1] for row in prepared_rows])
        rpc_batches = 1
    else:
        solved = [_run_arm_problem(robot, row[1]) for row in prepared_rows]
        rpc_batches = len(prepared_rows)
    stats['arm_ik_seconds'] = stats.get('arm_ik_seconds', 0.) + time.monotonic() - query_started
    stats['arm_ik_batches'] = stats.get('arm_ik_batches', 0) + len(prepared_rows)
    stats['arm_ik_rpc_batches'] = stats.get('arm_ik_rpc_batches', 0) + rpc_batches
    for (key, _, cache), result in zip(prepared_rows, solved):
        branches = result['branches']
        stats['arm_ik_calls'] += result['ik_calls']
        cache[key] = tuple(tuple(branch) for branch in branches)
        for index in pending_by_key[key][1]:
            results[index] = [list(branch) for branch in branches]
    return results


def valid_goal(planner, robot, start, goal, targets, limits, expanded=False):
    def reject(reason):
        counts = getattr(planner, '_TRUNK_REJECTIONS', None)
        if counts is None:
            counts = planner._TRUNK_REJECTIONS = {}
        counts[reason] = counts.get(reason, 0) + 1
        return False

    if not all(math.isfinite(v) and limits[0][i] <= v <= limits[1][i] for i,v in enumerate(goal)):
        return reject('joint_limits_or_nonfinite')
    if not within_candidate_envelope(goal, start, expanded=expanded):
        return reject('trunk_envelope')
    if goal[1] + planner.WHOLE_BODY_WAIST_LEG_WEIGHT * goal[0] >= planner.WHOLE_BODY_WAIST_LEG_LIMIT:
        return reject('waist_leg_constraint')
    if not backward_bend_candidate_ok(
            goal, start, planner.WHOLE_BODY_WAIST_LEG_WEIGHT,
            expanded=expanded):
        return reject('knee_hip_constraint')
    query = robot.get_collision_status(goal)
    if not isinstance(query, tuple) or len(query) < 2 or not query[0]:
        raise RuntimeError(f"trunk candidate geometry query unavailable: {query!r}")
    if query[1] != 0:
        return reject(f'controller_collision_code_{query[1]}')
    for side, target in targets.items():
        actual = planner.flange_pose_in_robot_base(robot, start, side, goal)
        position, angle = planner.pose_errors(actual, target)
        if (not math.isfinite(position) or not math.isfinite(angle)
                or position > 0.005 or angle > math.radians(3)):
            return reject(f'{side}_flange_FK')
    return True


def goal_key(planner, targets, limits):
    urdf = Path(planner.WHOLE_BODY_URDF_PATH or HERE / "config/monte02_description_collision.urdf")
    model = hashlib.sha256(urdf.read_bytes()).hexdigest() if urdf.is_file() else "unavailable"
    raw = json.dumps({"targets": targets, "limits": limits, "model": model,
                      "candidate_policy": "bounded_knee22_hip35_v2+adaptive_bidirectional_expansion_knee28_hip44_yaw45_v2",
                      "yaw_delta_max": float(os.environ.get("MOTION_TRUNK_YAW_DELTA_MAX", str(math.radians(30.0)))),
                      "knee_min_deg": float(os.environ.get("MOTION_TRUNK_KNEE_MIN_DEG", "-22.0")),
                      "hip_max_deg": float(os.environ.get("MOTION_TRUNK_HIP_MAX_DEG", "35.0")),
                      "expanded_yaw_delta_max": float(os.environ.get("MOTION_TRUNK_EXPANDED_YAW_DELTA_MAX", str(math.radians(45.0)))),
                      "expanded_knee_min_deg": float(os.environ.get("MOTION_TRUNK_EXPANDED_KNEE_MIN_DEG", "-28.0")),
                      "expanded_hip_max_deg": float(os.environ.get("MOTION_TRUNK_EXPANDED_HIP_MAX_DEG", "44.0")),
                      "search_timeout": float(os.environ.get("MOTION_TRUNK_SEARCH_TIMEOUT", "60")),
                      "expanded_search_timeout": float(os.environ.get("MOTION_TRUNK_EXPANDED_SEARCH_TIMEOUT", "45")),
                      "arm_branches": int(os.environ.get("MOTION_ARM_BRANCHES", "3")),
                      "expanded_arm_branches": int(os.environ.get("MOTION_ARM_BRANCHES_EXPANDED", "6")),
                      "expanded_arm_seed_delta": float(os.environ.get("MOTION_ARM_EXPANDED_SEED_DELTA", "0.70")),
                      "mirrored_waist_leg_limit": float(os.environ.get(
                          "MOTION_TRUNK_MIRRORED_WAIST_LEG_LIMIT", "0.32")),
                      "knee_hip_weight": planner.WHOLE_BODY_WAIST_LEG_WEIGHT,
                      "knee_hip_limit": planner.WHOLE_BODY_WAIST_LEG_LIMIT}, sort_keys=True)
    return hashlib.sha256(raw.encode()).hexdigest()


def cache_file():
    return Path(os.environ.get("MOTION_PAIR_CACHE", str(HERE / "trunk_pair_goal_cache.json")))


def read_cached_goals(planner, robot, start, targets, limits):
    path = cache_file()
    if not path.exists():
        return []
    data = json.loads(path.read_text())
    key = goal_key(planner, targets, limits)
    goals = []
    for row in data.get("entries", []):
        if row.get("key") != key:
            continue
        q = row.get("active_values", [])
        if len(q) != 17 or not all(math.isfinite(float(v)) for v in q):
            continue
        goal = list(start)
        for i,v in zip(ACTIVE,q):
            goal[i] = float(v)
        # An unused arm must stay at its measured posture in single-arm tasks.
        if any(max(abs(goal[i]-start[i]) for i in ARMS[side][1]) > 1e-6
               for side in ARMS if side not in targets):
            continue
        # Cached goals are checked with the expanded envelope so a previously
        # validated high-pose result can be reused immediately.  The live
        # search still exhausts the compact bank before considering new rows.
        if valid_goal(planner, robot, start, goal, targets, limits, expanded=True):
            goals.append(("17d_cache", goal))
    return goals


def save_goal(planner, goal, targets, limits):
    path = cache_file()
    key = goal_key(planner, targets, limits)
    values = [float(goal[i]) for i in ACTIVE]
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Cannot cache non-finite trunk/arm joints')
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.with_suffix(path.suffix+'.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        data = json.loads(path.read_text()) if path.exists() else {"version": 1, "entries": []}
        if any(row.get("key") == key and row.get("active_values") == values for row in data["entries"]):
            return
        data["entries"].append({"key": key, "targets": targets, "active_values": values,
                                "validation": "runtime_goal_fk_limits_geometry_queries",
                                "executed": False, "created_unix": time.time()})
        data["entries"] = data["entries"][-2048:]
        fd, temporary = tempfile.mkstemp(prefix='.trunk-goals-', dir=path.parent)
        try:
            with os.fdopen(fd, 'w') as stream:
                json.dump(data, stream, indent=2, allow_nan=False)
                stream.write('\n')
            os.replace(temporary, path)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)


def goals(planner, robot, start, targets, label, forced_trunk=None):
    begun = time.monotonic()
    before_rejections = dict(getattr(planner, '_TRUNK_REJECTIONS', {}))
    stats = _search_stats(planner)
    budget = float(os.environ.get("MOTION_TRUNK_SEARCH_TIMEOUT", "60"))
    expanded_budget = float(os.environ.get("MOTION_TRUNK_EXPANDED_SEARCH_TIMEOUT", "45"))
    if not math.isfinite(budget) or budget <= 0:
        raise ValueError("MOTION_TRUNK_SEARCH_TIMEOUT must be positive and finite")
    if not math.isfinite(expanded_budget) or expanded_budget <= 0:
        raise ValueError("MOTION_TRUNK_EXPANDED_SEARCH_TIMEOUT must be positive and finite")
    limits = limits19(robot)
    cached = read_cached_goals(planner, robot, start, targets, limits)
    if forced_trunk is not None:
        cached = [(name,q) for name,q in cached if max(abs(q[i]-forced_trunk[i]) for i in range(3)) < 1e-6]
    for name,q in sorted(cached, key=lambda row: sum(abs(row[1][i]-start[i]) for i in ACTIVE)):
        yield name,q
    compact_rows = [("forced", forced_trunk)] if forced_trunk is not None else postures(
        start, limits, planner.WHOLE_BODY_WAIST_LEG_WEIGHT,
        planner.WHOLE_BODY_WAIST_LEG_LIMIT)
    # Keep the normal 30-row bank on the latency-critical path.  If every
    # compact knee/hip/yaw posture fails, append only the extra bounded rows
    # (including +/-45 degree waist yaw) and retry with the same arm IK API.
    # This is deliberately separate from the 10-DoF whole-body sampler.
    expanded_rows = []
    if forced_trunk is None and os.environ.get(
            "MOTION_TRUNK_EXPAND_ON_FAILURE", "1").strip().lower() not in (
                "0", "false", "no", "off"):
        compact_keys = {tuple(round(value, 4) for value in trunk)
                        for _, trunk in compact_rows}
        all_expanded = postures(
            start, limits, planner.WHOLE_BODY_WAIST_LEG_WEIGHT,
            planner.WHOLE_BODY_WAIST_LEG_LIMIT, expanded=True)
        expanded_rows = [
            (name, trunk) for name, trunk in all_expanded
            if tuple(round(value, 4) for value in trunk) not in compact_keys
        ]
    diagnostics = []
    rows = ([(name, trunk, False) for name, trunk in compact_rows]
            + [(name, trunk, True) for name, trunk in expanded_rows])
    expanded_begun = None
    batch_size = int(os.environ.get("MOTION_TRUNK_IK_BATCH_SIZE", "2"))
    warmup_rows = int(os.environ.get("MOTION_TRUNK_IK_BATCH_WARMUP", "4"))
    if not 1 <= batch_size <= 32 or warmup_rows < 0:
        raise ValueError("MOTION_TRUNK_IK_BATCH_SIZE must be 1..32 and warmup non-negative")
    stats_before = dict(stats)
    cursor = 0
    side_order = list(targets)
    while cursor < len(rows):
        option, (_, _, expanded) = cursor + 1, rows[cursor]
        elapsed = time.monotonic() - begun
        if expanded:
            if expanded_begun is None:
                expanded_begun = time.monotonic()
                print(f"{label}: compact bank exhausted; opening expanded "
                      f"trunk search window ({expanded_budget:g}s)", flush=True)
            if time.monotonic() - expanded_begun >= expanded_budget:
                raise RuntimeError(f"{label}: expanded trunk search time budget "
                                   f"{expanded_budget:g}s exhausted")
        elif elapsed >= budget:
            if expanded_rows:
                cursor = len(compact_rows)
                continue
            raise RuntimeError(f"{label}: trunk search time budget {budget:g}s exhausted")

        expanded_first = len(compact_rows) + 1
        warmup = (option <= warmup_rows or
                  (expanded and option < expanded_first + warmup_rows))
        size = 1 if warmup else batch_size
        phase_rows = []
        for row in rows[cursor:cursor + size]:
            if row[2] != expanded:
                break
            phase_rows.append(row)
        if not phase_rows:
            cursor += 1
            continue
        end_option = cursor + len(phase_rows)
        phase = "expanded" if expanded else "compact"
        if len(phase_rows) == 1:
            print(f"{label}: checking {phase} knee/hip option {option}/{len(rows)} "
                  f"{phase_rows[0][1]}", flush=True)
        else:
            print(f"{label}: checking {phase} knee/hip options "
                  f"{option}-{end_option}/{len(rows)} in ordered IK batches "
                  f"(size={len(phase_rows)})", flush=True)

        states = []
        eligible = []
        for _, trunk, _ in phase_rows:
            state = list(start)
            state[:3] = trunk
            states.append(state)
            eligible.append(
                within_candidate_envelope(state, start, expanded=expanded)
                and trunk[1] + planner.WHOLE_BODY_WAIST_LEG_WEIGHT * trunk[0]
                < planner.WHOLE_BODY_WAIST_LEG_LIMIT)
        branches_by_row = [{} for _ in phase_rows]
        for side_index, side in enumerate(side_order):
            active = [i for i in range(len(states))
                      if eligible[i] and all(
                          branches_by_row[i].get(previous)
                          for previous in side_order[:side_index])]
            if not active:
                break
            solved = arm_branches_batch(
                planner, robot, start, [states[i] for i in active], side,
                targets[side], limits, expanded=expanded)
            for index, result in zip(active, solved):
                branches_by_row[index][side] = result

        for local_index, ((name, trunk, _), state, branches) in enumerate(
                zip(phase_rows, states, branches_by_row)):
            if not eligible[local_index]:
                continue
            diagnostics.append({"trunk": trunk, "expanded": expanded,
                                "branches": {s: len(v) for s, v in branches.items()}})
            if len(branches) != len(targets) or not all(branches.values()):
                continue
            combinations = []
            for combination in itertools.product(*(branches[s] for s in side_order)):
                goal = list(state)
                for side, joints in zip(side_order, combination):
                    for i, value in zip(ARMS[side][1], joints):
                        goal[i] = value
                combinations.append(goal)
            combinations.sort(key=lambda q: max(abs(q[i]-start[i]) for i in ACTIVE)
                              + 0.15*sum(abs(q[i]-start[i]) for i in ACTIVE))
            for goal in combinations:
                stats["goal_checks"] += 1
                if not valid_goal(planner, robot, start, goal, targets, limits,
                                  expanded=expanded):
                    continue
                print(f"{label}: trunk option={name}, knee_hip_yaw={trunk}, full_goal=17d", flush=True)
                delta = {key: stats.get(key, 0) - stats_before.get(key, 0)
                         for key in stats}
                print(f"{label}: search elapsed={time.monotonic()-begun:.3f}s; "
                      f"IK work={delta}; candidate order preserved; "
                      "execution has not started", flush=True)
                yield name, goal
        cursor += len(phase_rows)
    rejections = {key: count-before_rejections.get(key, 0)
                  for key, count in getattr(planner, '_TRUNK_REJECTIONS', {}).items()
                  if count > before_rejections.get(key, 0)}
    planner._TRUNK_LAST_FAILURE = {
        'label': label, 'goal_rejections': rejections,
        'compact_candidates': len(compact_rows),
        'expanded_candidates': len(expanded_rows),
        'search_elapsed_s': round(time.monotonic() - begun, 3),
        'ik_work': {key: stats.get(key, 0) - stats_before.get(key, 0)
                    for key in stats},
        'no_arm_IK_by_side': {side: sum(row['branches'].get(side) == 0
                                      for row in diagnostics)
                            for side in targets}}
    print(f"{label}: rejection summary: {planner._TRUNK_LAST_FAILURE}", flush=True)
    print(f"{label}: trunk search exhausted; {diagnostics}", flush=True)


def single_arm_path(planner, robot, start, target, side):
    begun = time.monotonic()
    failures = []
    for name,goal in goals(planner, robot, start, {side: target}, f"{side} target"):
        old = planner.WHOLE_BODY_PLANNING
        try:
            trunk_end = list(start)
            trunk_end[:3] = goal[:3]
            planner.require_collision_free_segment(robot, start, trunk_end, "candidate knee/hip transition")
            planner.WHOLE_BODY_PLANNING = False
            indices = ARMS[side][1]
            arm_path = planner.ompl_joint_path(robot, trunk_end, [goal[i] for i in indices], side,
                                              planner.component_joint_limits(robot, side))
            route = [list(start), trunk_end] + arm_path[1:]
            # Final interpolation uses the actual fixed-trunk execution route.
            for a,b in zip(route,route[1:]):
                planner.require_collision_free_segment(robot, a,b,"candidate complete route")
            if planner.MOTION_EXECUTION_MODE == "servoj":
                from continuous_joint_motion import build_trajectory, validate_trajectory
                planner.WHOLE_BODY_PLANNING = True
                speed = planner.JOINT_SPEED
                hz = float(os.environ.get("MOTION_HZ", "100"))
                # Validate both realtime phases before choosing this candidate.
                for phase, nodes, active in (("knee/hip", [start,trunk_end], range(3)),
                                             ("arm", arm_path, indices)):
                    timed = build_trajectory(nodes, active, speed, planner.JOINT_ACCELERATION, hz, True)
                    validate_trajectory(planner, robot, timed, f"candidate {phase} curve")
            save_goal(planner, goal, {side:target}, limits19(robot))
            print(f"{side}: trunk candidate path checked, option={name}, nodes={len(route)}, "
                  f"planning_elapsed={time.monotonic()-begun:.3f}s", flush=True)
            return route
        except RuntimeError as exc:
            failures.append(str(exc))
        finally:
            planner.WHOLE_BODY_PLANNING = old
    raise RuntimeError(f"{side}: all knee/hip candidates failed; {failures[-8:]}")
