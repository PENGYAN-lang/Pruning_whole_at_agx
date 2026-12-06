"""Paired branch workflow. Robot motion is owned by one coordinated process."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from dual_targets import SIDES, choose_fine_label, digest, fine_digest, make_tasks, validate_grasp_receipt

ROOT = Path(__file__).resolve().parents[2]
STATE_ROOT = Path(os.environ.get('PERSONAL_RUN_ROOT', ROOT/'runs/personal'/__import__('socket').gethostname()))
BASE = ROOT/'workflow.sh'


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix='.dual-', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as stream:
            json.dump(value, stream, indent=2, ensure_ascii=False)
            stream.write('\n')
        os.replace(temporary, path)
    finally:
        if Path(temporary).exists(): Path(temporary).unlink()


def read(path):
    return json.loads(Path(path).read_text())


def coarse_inputs():
    marker = STATE_ROOT/'latest_coarse.txt'
    if not marker.is_file():
        # A controller/network restart must not erase the current plant queue.
        # Recover the newest completed coarse directory and recreate the
        # pointer so dual-plan/dual-run can resume in a later shell.
        capture_root = STATE_ROOT.parent.parent/'captures'/__import__('socket').gethostname()/'coarse'
        candidates = sorted(capture_root.glob('*/fused'),
                            key=lambda p: p.stat().st_mtime if p.exists() else 0,
                            reverse=True)
        if candidates:
            marker.parent.mkdir(parents=True, exist_ok=True)
            marker.write_text(str(candidates[0])+'\n')
        else:
            raise ValueError('Run coarse successfully before creating a dual-arm queue')
    coarse = Path(marker.read_text().strip()).resolve()
    folder = coarse/'three_view_pretrain_3d'
    plan = folder/'secondary_view_plan.json'
    camera = folder/'camera_wrist_roll_flange_candidates.json'
    if not camera.exists(): camera = folder/'secondary_view_plan_wrist_roll_flange_candidates.json'
    return coarse, plan, camera


def create_queue():
    coarse, plan, camera = coarse_inputs()
    rounds = make_tasks(read(plan), read(camera))
    parent = STATE_ROOT/'dual'
    parent.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('%Y%m%d_%H%M%S_'), dir=parent))
    shutil.copy2(plan, directory/'coarse_plan.json')
    shutil.copy2(camera, directory/'coarse_cameras.json')
    state = {'version': 1, 'coarse': str(coarse), 'plan_sha256': digest(plan),
             'camera_sha256': digest(camera), 'active_round': 0, 'rounds': rounds,
             'unresolved_coarse_regions': read(plan).get('unresolved_region_ranks',[])}
    path = directory/'state.json'
    atomic_json(path, state)
    atomic_json(STATE_ROOT/'latest_dual.json', {'state': str(path)})
    return path, state


def queue(create=False):
    marker = STATE_ROOT/'latest_dual.json'
    if not marker.exists():
        if create: return create_queue()
        raise ValueError('No dual queue; run bash workflow.sh dual-plan')
    path = Path(read(marker)['state'])
    state = read(path)
    coarse, plan, camera = coarse_inputs()
    if str(coarse) != state['coarse'] or digest(plan) != state['plan_sha256'] or digest(camera) != state['camera_sha256']:
        raise ValueError('Coarse input changed. Run dual-plan to create a new branch queue; old results are archived')
    if digest(path.parent/'coarse_plan.json') != state['plan_sha256'] or digest(path.parent/'coarse_cameras.json') != state['camera_sha256']:
        raise ValueError('Dual queue camera/target snapshot changed')
    return path, state


def status(path, state):
    print('Dual queue: '+str(path))
    totals = {'assigned': 0, 'cut_recorded': 0, 'skipped_uncut': 0,
              'ready_to_cut': 0, 'blocked': 0, 'pending': 0}
    for i, row in enumerate(state['rounds']):
        completion = row.get('completion') or {}
        completed_targets = completion.get('targets', {})
        if completed_targets:
            totals['assigned'] += len(completed_targets)
            for item in completed_targets.values():
                outcome = item.get('outcome')
                if outcome in totals:
                    totals[outcome] += 1
        else:
            failed = row.get('skipped_targets', {})
            active = row.get('targets', {})
            totals['assigned'] += len(failed) + len(active)
            totals['blocked'] += len(failed)
            if 'grasp_motion' in row.get('results', {}):
                totals['ready_to_cut'] += len(active)
            else:
                totals['pending'] += len(active)
        branches = ', '.join(f"{s}=branch {t['branch_id']} y={t['center_xyz_base'][1]:+.3f}m"
                             for s,t in row['targets'].items())
        stages=[]
        for name,value in row['results'].items():
            if name=='fine_sha256': continue
            if name in ('capture','fine','grasp','closed','opened'):
                stages.append(f'{name}={len(value)}/{len(row["targets"])}')
            else:
                stages.append(name)
        print(f"{'>>' if i == state['active_round'] else '  '} round {i+1}: {branches}; stages={','.join(stages) or 'pending'}")
        if row.get('last_error'):
            label = ('last issue' if row.get('completion') else
                     'partial failure' if row.get('targets') and row.get('skipped_targets')
                     else 'blocked')
            print('   '+label+': '+json.dumps(row['last_error'],ensure_ascii=False))
        if row.get('completion'):
            print('   '+row['completion']['outcome']+': '+row['completion']['reason'])
        if row.get('skipped_targets'):
            print('   skipped targets: '+', '.join(
                f"{s}=branch {v['branch_id']} reason={v.get('reason', 'unspecified')}"
                for s,v in row['skipped_targets'].items()))
    print('Progress totals: '+', '.join(f'{key}={value}' for key,value in totals.items()),
          flush=True)
    if state['active_round'] >= len(state['rounds']):
        skipped = sum(
            sum(1 for item in row.get('completion', {}).get('targets', {}).values()
                if item.get('outcome') == 'skipped_uncut')
            for row in state['rounds'])
        print(f'All queued rounds processed; skipped/uncut branch targets={skipped}. '
              'Queue exhaustion does not prove every physical branch was cut.')
    if state.get('unresolved_coarse_regions'):
        print('Coarse regions without camera poses (not queued): '+str(state['unresolved_coarse_regions']))


def require_stage(row, key):
    if key not in row['results']:
        raise ValueError('Missing successful '+key+' for the current target pair')


def require_all_sides(row, key):
    require_stage(row,key)
    if set(row['results'][key]) != set(row['targets']):
        raise ValueError(key+' did not complete for every assigned arm')


def active_sides(row):
    return list(row.get('targets', {}))


def pending_stage(row):
    """Locate the first incomplete stage without querying a robot."""
    for key in ('camera_motion', 'capture', 'fine', 'grasp', 'grasp_motion', 'closed', 'opened'):
        if key == 'opened' and completed_double_cut(row):
            continue
        if key not in row['results']:
            return key
        if key in ('capture', 'fine', 'grasp', 'closed', 'opened'):
            if set(row['results'][key]) != set(row['targets']):
                return key
    return 'complete'


def cut_record_complete(record, side, required=None):
    expected = {'double-cut': 2, 'triple-cut': 3}.get(record.get('action'))
    return (expected is not None and (required is None or expected == required)
            and record.get('requested_cycles', expected) == expected
            and record.get('cycles_per_side', {}).get(side) == expected
            and side in record.get('completed_sides', []))


def completed_double_cut(row):
    """Accept verified new triple cuts and historical double-cut receipts."""
    cycles = row['results'].get('cut_cycles', {})
    if not row['targets'] or set(cycles) != set(row['targets']):
        return False
    for side, receipt in cycles.items():
        if digest(receipt['path']) != receipt['sha256']:
            raise ValueError('Cut-cycle receipt changed; physical cut needs operator confirmation')
        record = read(receipt['path'])
        if not cut_record_complete(record, side):
            return False
    return True


def side_double_cut_complete(receipt, side):
    if digest(receipt['path']) != receipt['sha256']:
        raise ValueError('Cut-cycle receipt changed; inspect before advancing')
    record = read(receipt['path'])
    return cut_record_complete(record, side)


def reconcile_cut_attempts(path, state, row):
    """Recover a durable cut receipt or stop if actuator state is unknown."""
    attempts = row['results'].get('cut_attempts', {})
    cycles = row['results'].setdefault('cut_cycles', {})
    changed = False
    for side, attempt in attempts.items():
        if attempt.get('status') not in ('running', 'unknown'):
            continue
        receipt_path = attempt.get('path')
        if not receipt_path or not Path(receipt_path).is_file():
            raise ValueError(f'{side} cut attempt has no final receipt; inspect the gripper before resuming')
        record = read(receipt_path)
        receipt = {'path': str(receipt_path), 'sha256': digest(receipt_path)}
        if cut_record_complete(record, side, required=attempt.get('required_cycles')):
            cycles[side] = receipt
            attempt.update(status='completed', sha256=receipt['sha256'])
        elif record.get('status') == 'failed':
            attempt.update(status='failed', sha256=receipt['sha256'],
                           reason=record.get('error', 'controller cut cycle failed'))
        else:
            raise ValueError(f'{side} cut receipt is incomplete or unrecognized; inspect before resuming')
        changed = True
    if changed:
        atomic_json(path, state)


def actuate_round_grippers(mode, path, state, row, directory, automatic=False):
    require_stage(row, 'grasp_motion')
    if mode == 'open':
        require_all_sides(row, 'closed')
        completed = row['results'].setdefault('opened', [])
        for side in active_sides(row):
            if side not in completed:
                child('open', side)
                completed.append(side)
                atomic_json(path, state)
        return
    cycles = row['results'].setdefault('cut_cycles', {})
    pending = [side for side in active_sides(row) if side not in cycles]
    if not pending:
        if not completed_double_cut(row):
            raise ValueError('Invalid cut-cycle receipt; inspect before another cut')
        print('Recorded cut strokes already completed; no repeated close sent.', flush=True)
        return
    attempts = row['results'].setdefault('cut_attempts', {})
    repeated = [side for side in pending if side in attempts]
    if repeated:
        raise ValueError('Cut already attempted for '+','.join(repeated)+
                         '; inspect its receipt instead of sending another close')
    row['results'].pop('opened', None)
    receipt = directory / ('cut_cycles_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    runner = Path(os.environ['GRASPGENX_ROOT'])/'scripts/ee_pose/gripper.py'
    for side in pending:
        attempts[side] = {'status': 'running', 'path': str(receipt),
                          'action': 'triple-cut', 'required_cycles': 3,
                          'started_at': datetime.now().astimezone().isoformat()}
    atomic_json(path, state)
    try:
        subprocess.run([sys.executable, str(runner), ','.join(pending), 'triple-cut',
                        '--receipt', str(receipt)], check=True)
    finally:
        if receipt.is_file():
            record = read(receipt)
            for side in pending:
                attempt = attempts[side]
                attempt['sha256'] = digest(receipt)
                if cut_record_complete(record, side, required=3):
                    attempt['status'] = 'completed'
                    cycles[side] = {'path': str(receipt), 'sha256': digest(receipt)}
                    closed = row['results'].setdefault('closed', [])
                    if side not in closed:
                        closed.append(side)
                elif record.get('status') == 'failed':
                    attempt['status'] = 'failed'
                    attempt['reason'] = record.get('error', 'controller cut cycle failed')
                else:
                    attempt['status'] = 'unknown'
        else:
            for side in pending:
                attempts[side]['status'] = 'unknown'
        atomic_json(path, state)
    if not completed_double_cut(row):
        raise ValueError('Three verified controller strokes did not complete for every assigned side')
    if automatic:
        print('Three controller cut strokes completed; physical severance is not sensor-verified. '
              'The automatic workflow will continue to the next group.', flush=True)
    else:
        print('Three cut strokes completed; no separate open both required. '
              'Confirm the physical cut, then dual-next. Next camera motion opens fully.', flush=True)


def advance_round(path, state, manual_cut=False, inspection=False):
    """Advance exactly one row; an explicit manual advance may skip an uncut row.

    This function never sends robot/gripper commands and never fabricates
    successful fine/grasp/motion or close/open receipts for skipped targets.
    """
    index = state['active_round']
    if not 0 <= index < len(state['rounds']):
        raise ValueError('Queue complete; no remaining round to advance')
    row = state['rounds'][index]
    stage = pending_stage(row)
    reached_cutting_pose = 'grasp_motion' in row['results']
    if not (manual_cut or inspection):
        require_stage(row, 'grasp_motion')
        require_all_sides(row, 'closed')
        if not completed_double_cut(row):
            require_all_sides(row, 'opened')
    if inspection and any(row["results"].get(key) for key in ("closed", "cut_attempts", "cut_cycles")):
        raise ValueError("Cut attempt already recorded; inspect receipts before advancing")
    skipped = inspection or (manual_cut and not reached_cutting_pose)
    outcome = 'skipped_uncut' if skipped else 'cut_recorded'
    reason = (f'Operator advanced before {stage} completed; targets left uncut.' if skipped
              else 'Operator confirmed cutting; full reopening occurs before next camera motion.' if manual_cut
              else 'Recorded controller cut strokes completed; operator advanced; full reopening deferred to next camera motion.'
              if completed_double_cut(row) else 'Workflow close/open completed for all assigned sides.')
    if inspection:
        reason = "Operator finished inspection without cutting."
    completed_targets = {
        side: completion_target_record(
            row, side, task, outcome, reason,
        )
        for side, task in row['targets'].items()
    }
    completed_targets.update({
        side: completion_target_record(
            row, side, item.get('target', {'branch_id': item['branch_id']}),
            'skipped_uncut', item.get('reason', 'target failed before completion'), item,
        )
        for side, item in row.get('skipped_targets', {}).items()
    })
    row['completion'] = {
        'outcome': outcome,
        'method': 'inspection' if inspection else 'manual_advance' if manual_cut else 'workflow',
        'reason': reason,
        'last_stage': stage,
        'targets': completed_targets,
        'recorded_at': datetime.now().astimezone().isoformat(),
    }
    state['active_round'] = index+1
    atomic_json(path, state)
    print(f'Round {index+1}: {outcome}; {reason} '
          'No movement or gripper command sent. Next dual-run uses the next round.', flush=True)


def child(mode, side, **overrides):
    env = dict(os.environ, **{k: str(v) for k,v in overrides.items()})
    subprocess.run(['bash', str(BASE), mode, side], env=env, check=True)


def invalidate_from(row, stage):
    stages = ('capture', 'fine', 'fine_sha256', 'grasp', 'grasp_motion', 'closed', 'cut_cycles', 'opened')
    for key in stages[stages.index(stage):]:
        row['results'].pop(key, None)
    row.pop('last_error', None)


def capture_round(path, state, row, sides, automatic=False):
    require_stage(row, 'camera_motion')
    captures = row['results'].setdefault('capture', {})
    errors = {}
    # The FFS capture service owns camera scheduling, so capture assigned sides
    # serially while preserving one paired queue row.
    for side in list(sides):
        if side not in row.get('targets', {}):
            continue
        if side in captures:
            continue
        print(f'[capture {side}] capturing current assigned branch', flush=True)
        try:
            child('capture', side)
            captures[side] = (STATE_ROOT / f'latest_capture_{side}.txt').read_text().strip()
            atomic_json(path, state)
        except Exception as exc:
            errors[side] = str(exc)
            print(f'[capture {side}] FAILED: {exc}', flush=True)
    if errors:
        record_skipped_targets(path, state, row, 'capture', errors)
        if not active_sides(row):
            followup = ('the automatic workflow will skip this group.' if automatic else
                        'wait for the operator to run dual-next --skip-round.')
            print('Capture failed for '+','.join(errors)+
                  '; no assigned side remains. This round is blocked; '+followup, flush=True)
            return False
        print('Capture failed for '+','.join(errors)+'; continuing surviving side(s) '
              +','.join(active_sides(row))+' as a single-arm round.', flush=True)
    return bool(active_sides(row))


def fine_round(path, state, row, directory, sides, automatic=False):
    require_all_sides(row, 'capture')
    sides = [side for side in sides if side in row.get('targets', {})]
    centers = {t['branch_id']: t['center_xyz_base']
               for r in state['rounds'] for t in r['targets'].values()}
    fine = row['results'].setdefault('fine', {})
    hashes = row['results'].setdefault('fine_sha256', {})
    skipped = row.setdefault('skipped_targets', {})
    errors = {}
    for side in sides:
        try:
            if side in fine:
                if fine_digest(fine[side]) != hashes.get(side):
                    raise ValueError('Saved fine input changed; rerun fine both explicitly')
                continue
            print(f'[fine {side}] processing saved capture; no new photograph or motion', flush=True)
            child('fine', side, PRUNING_FINE_SOURCE=row['results']['capture'][side])
            receipt = read(STATE_ROOT / f'latest_successful_fine_{side}.json')
            folder = Path(tempfile.mkdtemp(prefix=side + '_fine_', dir=directory)) / 'graspgenx_input'
            task = row['targets'][side]
            bind_fine_input(receipt['grasp_input'], folder, task)
            fine[side] = str(folder)
            hashes[side] = fine_digest(folder)
            atomic_json(path, state)
        except Exception as exc:
            errors[side] = str(exc)
            attempt_marker = STATE_ROOT/f'latest_fine_attempt_{side}.json'
            latest = read(attempt_marker) if attempt_marker.is_file() else {}
            attempt_capture = latest.get('capture') or row['results']['capture'].get(side)
            attempt = collect_fine_attempt(attempt_capture, side, str(exc),
                                           row['targets'][side])
            if attempt.get('reason'):
                errors[side] = attempt['reason']
            row.setdefault('fine_attempts', {}).setdefault(side, []).append(attempt)
            skipped[side] = {'branch_id': row['targets'][side]['branch_id'],
                             'target': row['targets'][side], 'reason': errors[side],
                             'failure_stage': attempt.get('failure_stage', 'fine_to_grasp_handoff_validation'),
                             'fine_attempt': attempt,
                             'artifacts': {'capture': str(attempt_capture) if attempt_capture else None}}
            print(f'[fine {side}] FAILED: {errors[side]}', flush=True)
    if errors:
        for side, reason in errors.items():
            skipped[side].update({'branch_id': row['targets'][side]['branch_id'],
                                  'target': row['targets'][side], 'reason': reason})
            row['targets'].pop(side, None)
        row['last_error'] = {'stage': 'fine', 'sides': errors,
                             'continued_sides': active_sides(row)}
        atomic_json(path, state)
        if not active_sides(row):
            followup = ('the automatic workflow will skip this group.' if automatic else
                        'run dual-next --skip-round before the next dual-run.')
            print('Fine failed for '+','.join(errors)+
                  '; no assigned side remains. This round is blocked; '+followup, flush=True)
            return False
        print('Fine failed for '+','.join(errors)+'; continuing surviving side(s) '
              +','.join(active_sides(row))+' as a single-arm round. '
              'Failed side(s) are recorded as skipped_uncut.', flush=True)
        atomic_json(path, state)
        return True
    row.pop('last_error', None)
    atomic_json(path, state)
    return True


def generate_grasp(side, source, *, flange_candidates=None):
    overrides = {
        'PRUNING_GRASP_INPUT': source,
        'GRIPPER_CANDIDATES_PATH': STATE_ROOT / f'gripper_wrist_roll_flange_candidates_{side}.json',
        'GRASPGENX_VIS_PORT': 8088 if side == 'left' else 8089,
    }
    if flange_candidates is not None:
        overrides['GRASPGENX_FLANGE_CANDIDATES_PER_OBJECT'] = flange_candidates
    child('grasp', side, **overrides)
    receipt = read(STATE_ROOT / f'latest_grasp_{side}.json')
    data = validate_grasp_receipt(receipt, source)
    if not data.get(side + '_wrist_roll_flange') and 'GRASPGENX_NUM_GRASPS' not in os.environ:
        print(f'[grasp {side}] no candidates at 10000 samples; retrying at 20000', flush=True)
        child('grasp', side, **dict(overrides, GRASPGENX_NUM_GRASPS=20000))
        receipt = read(STATE_ROOT / f'latest_grasp_{side}.json')
        data = validate_grasp_receipt(receipt, source)
    candidates_for_grasp(data, side)
    return receipt


def available_memory_gib():
    try:
        for line in Path('/proc/meminfo').read_text().splitlines():
            if line.startswith('MemAvailable:'):
                return int(line.split()[1]) / 2**20
    except (OSError, ValueError):
        pass
    return None


def grasp_round(path, state, row, directory, sides, automatic=False):
    require_all_sides(row, 'fine')
    sides = [side for side in sides if side in row.get('targets', {})]
    receipts = row['results'].setdefault('grasp', {})
    errors = {}
    parallel = (len(sides) > 1 and os.environ.get('GRASPGENX_DUAL_PARALLEL', '1') != '0')
    available = available_memory_gib()
    minimum = float(os.environ.get('GRASPGENX_PARALLEL_MIN_AVAILABLE_GIB', '8'))
    if parallel and available is not None and available < minimum:
        print(f'[grasp] available unified memory {available:.1f} GiB < {minimum:.1f} GiB; '
              'running the assigned sides sequentially to limit memory use', flush=True)
        parallel = False
    with ThreadPoolExecutor(max_workers=2 if parallel else 1) as pool:
        jobs = {}
        if parallel:
            for side in sides:
                source = row['results']['fine'].get(side)
                try:
                    if (side not in receipts and source is not None and
                            fine_digest(source) == row['results']['fine_sha256'].get(side)):
                        jobs[side] = pool.submit(generate_grasp, side, source)
                except (OSError, ValueError):
                    # Let the per-side handler below preserve the other arm.
                    continue
        for side in sides:
            try:
                source = row['results']['fine'][side]
                if fine_digest(source) != row['results']['fine_sha256'][side]:
                    raise ValueError('Bound fine input changed; run fine both again')
                if side in receipts:
                    candidates_for_grasp(validate_grasp_receipt(receipts[side], source), side)
                    continue
                print(f'[grasp {side}] generating scissors flange candidates', flush=True)
                receipt = jobs[side].result() if side in jobs else generate_grasp(side, source)
                output = directory / (side + '_grasp_' + receipt['sha256'][:12] + '.json')
                shutil.copy2(receipt['candidates'], output)
                receipt['candidates'] = str(output)
                receipts[side] = receipt
                atomic_json(path, state)
            except Exception as exc:
                errors[side] = str(exc)
                print(f'[grasp {side}] FAILED: {exc}', flush=True)
    if errors:
        skipped = row.setdefault('skipped_targets', {})
        for side, reason in errors.items():
            artifacts = {key: row['results'].get(key, {}).get(side)
                         for key in ('capture', 'fine', 'grasp')
                         if row['results'].get(key, {}).get(side) is not None}
            skipped[side] = dict(skipped.get(side, {}),
                                 branch_id=row['targets'][side]['branch_id'],
                                 target=row['targets'][side], reason=reason,
                                 failure_stage='graspgenx',
                                 artifacts=artifacts)
            row['targets'].pop(side, None)
        row['last_error'] = {'stage': 'grasp', 'sides': errors,
                             'continued_sides': active_sides(row)}
        atomic_json(path, state)
        if not active_sides(row):
            followup = ('the automatic workflow will skip this group.' if automatic else
                        'run dual-next --skip-round before the next dual-run.')
            print('Grasp failed for '+','.join(errors)+
                  '; no assigned side remains. This round is blocked; '+followup, flush=True)
            return False
        print('Grasp failed for '+','.join(errors)+'; continuing surviving side(s) '
              +','.join(active_sides(row))+' as a single-arm round. ', flush=True)
    return True


def record_skipped_targets(path, state, row, stage, errors):
    """Remove failed sides while preserving an auditable uncut receipt."""
    skipped = row.setdefault('skipped_targets', {})
    for side, reason in errors.items():
        task = row['targets'].get(side)
        if task is None:
            continue
        artifacts = {key: row['results'].get(key, {}).get(side)
                     for key in ('capture', 'fine', 'grasp')
                     if row['results'].get(key, {}).get(side) is not None}
        if row['results'].get('cut_attempts', {}).get(side) is not None:
            artifacts['cut_attempt'] = row['results']['cut_attempts'][side]
        skipped[side] = dict(skipped.get(side, {}), branch_id=task['branch_id'],
                             target=task, reason=reason, failure_stage=stage,
                             artifacts=artifacts)
        row['targets'].pop(side, None)
    row['last_error'] = {'stage': stage, 'sides': errors,
                         'continued_sides': active_sides(row)}
    atomic_json(path, state)


def finish_automatic_round(path, state, row):
    """Record per-branch outcomes and advance without recapturing failures."""
    index = state['active_round']
    targets = {}
    cycles = row['results'].get('cut_cycles', {})
    for side, task in row.get('targets', {}).items():
        receipt = cycles.get(side)
        cut = bool(receipt and side_double_cut_complete(receipt, side))
        attempt = row['results'].get('cut_attempts', {}).get(side, {})
        reason = ('controller completed all recorded close cycles; physical severance is not sensor-verified'
                  if cut else attempt.get('reason') or
                  row.get('last_error', {}).get('sides', {}).get(side) or
                  'no complete cut-cycle receipt; branch left uncut')
        targets[side] = completion_target_record(
            row, side, task, 'cut_recorded' if cut else 'skipped_uncut', reason,
            failure_stage=None if cut else (
                row.get('last_error', {}).get('stage') or ('cut' if attempt else None)
            ),
        )
        targets[side]['cut_cycle'] = receipt if cut else None
    for side, item in row.get('skipped_targets', {}).items():
        targets[side] = completion_target_record(
            row, side, item.get('target', {'branch_id': item['branch_id']}),
            'skipped_uncut', item.get('reason', 'target failed before cut'), item,
        )
    outcomes = [item['outcome'] for item in targets.values()]
    cut_count = sum(item == 'cut_recorded' for item in outcomes)
    if cut_count:
        reason = ('Controller cut cycles completed for surviving side(s); physical severance is not '
                  'sensor-verified. Failed targets were skipped without recapture.')
    else:
        reason = ('No assigned side reached a cutting pose; all targets were skipped without '
                  'recapture. No close/open cut command was sent.')
    row['completion'] = {
        'outcome': 'cut_recorded' if 'cut_recorded' in outcomes else 'skipped_uncut',
        'method': 'automatic_cut_cycles',
        'reason': reason,
        'targets': targets,
        'recorded_at': datetime.now().astimezone().isoformat(),
    }
    state['active_round'] = index + 1
    atomic_json(path, state)
    print(f'Round {index+1}: {row["completion"]["outcome"]}; '
          f'branches={len(targets)}; no recapture. Advancing to the next group.', flush=True)


def completion_target_record(row, side, task, outcome, reason, failure=None,
                             failure_stage=None):
    """Snapshot one branch's outcome and artifact paths into its final receipt."""
    results = row.get('results', {})
    artifacts = {
        key: results.get(key, {}).get(side)
        for key in ('capture', 'fine', 'grasp', 'cut_attempts', 'cut_cycles')
        if results.get(key, {}).get(side) is not None
    }
    record = {
        'branch_id': task.get('branch_id'),
        'outcome': outcome,
        'reason': reason,
        'artifacts': artifacts,
    }
    if failure:
        artifacts.update(failure.get('artifacts') or {})
        attempt = failure.get('fine_attempt') or {}
        if attempt:
            artifacts['capture'] = artifacts.get('capture') or attempt.get('capture')
            if attempt.get('diagnostics_file'):
                artifacts['fine_attempt_diagnostics'] = attempt['diagnostics_file']
            output_dirs = [item.get('directory') for item in attempt.get('outputs', [])
                           if item.get('directory')]
            if output_dirs:
                artifacts['fine_attempt_outputs'] = output_dirs
            failure_stage = failure_stage or attempt.get('failure_stage')
        failure_stage = failure_stage or failure.get('failure_stage')
    if failure_stage:
        record['failure_stage'] = failure_stage
    return record


def run_automatic_queue(path, state):
    """Run every queued pair once, cutting surviving sides and skipping failures."""
    while state['active_round'] < len(state['rounds']):
        index = state['active_round']
        row = state['rounds'][index]
        directory = path.parent/f'round_{index+1:02d}'
        directory.mkdir(exist_ok=True)
        reconcile_cut_attempts(path, state, row)
        failed_attempts = {
            side: attempt.get('reason', 'previous cut-cycle attempt failed')
            for side, attempt in row['results'].get('cut_attempts', {}).items()
            if attempt.get('status') == 'failed' and side in row.get('targets', {})
        }
        if failed_attempts:
            record_skipped_targets(path, state, row, 'cut', failed_attempts)

        if active_sides(row):
            completed = run_round_until_cut(path, state, row, directory,
                                            recapture=False, automatic=True)
            if completed and 'grasp_motion' in row['results']:
                reconcile_cut_attempts(path, state, row)
                failed_attempts = {
                    side: attempt.get('reason', 'cut-cycle attempt failed')
                    for side, attempt in row['results'].get('cut_attempts', {}).items()
                    if attempt.get('status') == 'failed' and side in row.get('targets', {})
                }
                if failed_attempts:
                    record_skipped_targets(path, state, row, 'cut', failed_attempts)
                if active_sides(row):
                    try:
                        actuate_round_grippers('close', path, state, row, directory,
                                               automatic=True)
                    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
                        row['last_error'] = {'stage': 'cut', 'error': str(exc)}
                        atomic_json(path, state)
                        reconcile_cut_attempts(path, state, row)
                        failed_attempts = {
                            side: attempt.get('reason', str(exc))
                            for side, attempt in row['results'].get('cut_attempts', {}).items()
                            if attempt.get('status') == 'failed' and side in row.get('targets', {})
                        }
                        if failed_attempts:
                            record_skipped_targets(path, state, row, 'cut', failed_attempts)
                        # A missing/unknown receipt is deliberately fatal: the
                        # physical gripper state cannot be inferred safely.
                        if any(attempt.get('status') in ('running', 'unknown')
                               for attempt in row['results'].get('cut_attempts', {}).values()):
                            raise
            elif active_sides(row):
                print(f'Round {index+1}: no side reached a cutting pose; '
                      'skipping this group without a gripper command.', flush=True)
        finish_automatic_round(path, state, row)
        status(path, state)
    status(path, state)


def retry_grasp_candidate_pool(path, state, row, directory, side, failure):
    """One bounded candidate-export retry after planning failed before movement.

    Reuse the same photo, fine target, sample count and model configuration.
    This is not a retry after execution or an unknown controller outcome.
    """
    if 'No joint solution/path for this assigned pair; no arm motion sent.' not in str(failure):
        raise failure
    # The normal export contains 10 poses: five direct/no-flip candidates are
    # tried first, then at most five score-ranked fallback poses are checked.
    # A retry must still export all 10; the fallback setting controls how many
    # of the already-exported fallback poses are planned, not model output.
    fallback_count = int(os.environ.get('GRASPGENX_MOTION_FALLBACK_CANDIDATES', '5'))
    if fallback_count == 0:
        raise failure
    if not 5 <= fallback_count <= 10:
        raise ValueError('GRASPGENX_MOTION_FALLBACK_CANDIDATES must be 0 or 5..10')
    export_count = max(10, fallback_count)
    source = row['results']['fine'][side]
    fingerprint = fine_digest(source)
    if fingerprint != row['results']['fine_sha256'][side]:
        raise ValueError('Bound fine input changed before candidate retry')
    attempts = row['results'].setdefault('grasp_candidate_retries', {})
    previous = attempts.get(side)
    if previous and previous.get('fine_sha256') == fingerprint:
        raise failure
    attempt = {'fine_sha256': fingerprint, 'input': source, 'status': 'generating',
               'candidate_count': export_count,
               'fallback_candidate_count': fallback_count,
               'original_failure': str(failure),
               'previous_grasp': dict(row['results']['grasp'][side])}
    attempts[side] = attempt
    atomic_json(path, state)
    print(f'[grasp {side}] exported poses could not be planned; retrying once '
          f'with {export_count} exported candidates and trying up to '
          f'{fallback_count} fallback poses from the same saved fine target; '
          'no recapture or fine inference', flush=True)
    try:
        receipt = generate_grasp(side, source, flange_candidates=export_count)
        output = directory / (side+'_grasp_'+receipt['sha256'][:12]+'.json')
        shutil.copy2(receipt['candidates'], output)
        receipt = dict(receipt, candidates=str(output))
        row['results']['grasp'][side] = receipt
        attempt.update(status='planning', grasp=receipt)
        atomic_json(path, state)
        move('grasp', path, state, row, directory, False,
             target_sides=(side,), reset_state=False)
        attempt['status'] = 'reached_cutting_pose'
    except Exception as exc:
        attempt.update(status='failed', reason=str(exc))
        raise
    finally:
        atomic_json(path, state)


def move_assigned_side(path, state, row, directory, kind, side):
    try:
        move(kind, path, state, row, directory, False,
             target_sides=(side,), reset_state=False)
    except Exception as exc:
        if kind != 'grasp':
            raise
        retry_grasp_candidate_pool(path, state, row, directory, side, exc)


def move_surviving_sides(path, state, row, directory, kind, automatic=False):
    """Move a paired target, retrying each side if the pair is rejected.

    A failed paired request is not allowed to erase a side that can still be
    moved independently.  The motion helper writes a per-side receipt for
    these retries so the later close/open and manual advance stages know which
    arms actually reached a cutting pose.
    """
    original = dict(row.get('targets', {}))
    if not original:
        return False
    try:
        move(kind, path, state, row, directory, False)
        return True
    except Exception as paired_exc:
        if len(original) == 1:
            side = next(iter(original))
            # Keep the fast paired trunk-candidate planner authoritative.  A
            # failed one-sided request must never silently switch to the
            # expensive 10DoF whole-body sampler: that changes motion timing
            # and can leave later stages using a different posture policy.
            # The planner itself may retry its expanded discrete trunk bank;
            # after that, record this side as skipped and let the automatic
            # queue advance without recapture.
            if kind == 'grasp':
                try:
                    retry_grasp_candidate_pool(path, state, row, directory, side, paired_exc)
                    return True
                except Exception as retry_exc:
                    paired_exc = retry_exc
            record_skipped_targets(path, state, row, kind+'_motion', {side: str(paired_exc)})
            print(f'{kind} motion failed for {side}: {paired_exc}; '
                  'no surviving side remains for this round.', flush=True)
            return False
        print(f'Paired {kind} motion failed: {paired_exc}; retrying each assigned '
              'side independently.', flush=True)

        # Clear only the downstream receipt from the failed paired attempt.
        # Each single-side retry keeps the previous successful side receipt.
        if kind == 'camera':
            row['results'].clear()
        else:
            for name in ('grasp_motion', 'grasp_motion_by_side', 'closed', 'cut_cycles', 'opened'):
                row['results'].pop(name, None)
        atomic_json(path, state)
        errors = {}
        for side in original:
            try:
                move_assigned_side(path, state, row, directory, kind, side)
            except Exception as side_exc:
                errors[side] = str(side_exc)
                print(f'{kind} motion failed for {side}: {side_exc}', flush=True)
        row['targets'] = original
        if errors:
            record_skipped_targets(path, state, row, kind+'_motion', errors)
        if not active_sides(row):
            followup = ('the automatic workflow will skip this group.' if automatic else
                        'run dual-next --skip-round, then dual-run.')
            print(f'{kind} motion failed for every assigned side; '
                  f'this round is blocked; {followup}', flush=True)
            return False
        failed = ','.join(sorted(errors)) if errors else 'none'
        print(f'{kind} motion survived on '+','.join(active_sides(row))+
              f'; failed side(s): {failed}. Continuing with the surviving side(s).',
              flush=True)
        return True


def run_round_until_cut(path, state, row, directory, recapture=False, automatic=False,
                        recapture_all=False):
    """Advance one row through grasp approach, then stop before cutting."""
    if recapture_all:
        if any(item.get('status') in ('running', 'unknown')
               for item in row['results'].get('cut_attempts', {}).values()):
            raise ValueError('Inspect the running/unknown cut receipt before recapturing all sides')
        # Explicit full recapture replaces live references, not disk files.
        # Keep the old photographs, grasp outputs and failures traceable.
        row.setdefault('recapture_history', []).append(json.loads(json.dumps({
            'mode': 'all', 'recorded_at': datetime.now().astimezone().isoformat(),
            'results': row['results'], 'targets': row.get('targets', {}),
            'skipped_targets': row.get('skipped_targets', {}),
            'last_error': row.get('last_error')})))
        for side, item in row.get('skipped_targets', {}).items():
            if isinstance(item.get('target'), dict):
                row['targets'][side] = item['target']
        row['results'] = {}
        row.pop('skipped_targets', None)
        row.pop('last_error', None)
        recapture = False
        atomic_json(path, state)
        print('RECAPTURE_ALL: restarting this round from paired camera motion; '
              'old photos/results archived; no cutting command sent', flush=True)
    recapture_sides = []
    already_at_cut_sides = []
    preserved_cut_receipts = {}
    if recapture:
        has_cut_motion = 'grasp_motion' in row['results']
        if has_cut_motion:
            # A partial round may already have one arm at its cutting pose.
            # Keep it there and retry only targets recorded as skipped.
            already_at_cut_sides = active_sides(row)
            if not row.get('skipped_targets'):
                raise ValueError('Already at cutting poses; no failed side is available for recapture')
            previous_by_side = row['results'].get('grasp_motion_by_side', {})
            for side in already_at_cut_sides:
                if side in previous_by_side:
                    preserved_cut_receipts[side] = previous_by_side[side]
                elif isinstance(row['results']['grasp_motion'], str):
                    preserved_cut_receipts[side] = row['results']['grasp_motion']
        # Restore targets removed after a previous fine/grasp/motion failure.
        # Their original camera/coarse assignment is kept in the skipped entry
        # so an explicit recapture can retry exactly those branches.
        restored = []
        for side, item in list(row.get('skipped_targets', {}).items()):
            target = item.get('target')
            if isinstance(target, dict):
                row['targets'][side] = target
                row['skipped_targets'].pop(side, None)
                restored.append(side)
        if restored:
            print('Recapture restored failed side(s): '+','.join(restored), flush=True)
        recapture_sides = restored
        # Keep every successful side's saved work. Failed-side receipts were
        # removed when the failure was recorded; clear its motion receipt too.
        for side in recapture_sides:
            for stage in ('capture', 'fine', 'fine_sha256', 'grasp'):
                row['results'].get(stage, {}).pop(side, None)
            for stage in ('camera_motion_by_side', 'grasp_motion_by_side'):
                row['results'].get(stage, {}).pop(side, None)
        row.pop('last_error', None)
        atomic_json(path, state)
    if not active_sides(row):
        raise ValueError('This round has no active sides; use dual-next --skip-round to continue')
    if recapture_sides:
        # Move only failed sides back to their camera poses while holding the
        # successful side at its existing cutting pose.
        camera_errors = {}
        for side in recapture_sides:
            try:
                move('camera', path, state, row, directory, False,
                     target_sides=(side,), reset_state=False)
            except Exception as exc:
                camera_errors[side] = str(exc)
                print(f'[recapture camera {side}] FAILED: {exc}', flush=True)
        if camera_errors:
            record_skipped_targets(path, state, row, 'recapture_camera', camera_errors)
            recapture_sides = [side for side in recapture_sides
                               if side not in camera_errors]
        if recapture_sides and not capture_round(path, state, row, recapture_sides):
            return False
        if recapture_sides and not fine_round(path, state, row, directory, recapture_sides):
            return False
        recapture_sides = [side for side in recapture_sides
                           if side in row.get('targets', {})]
        if recapture_sides and not grasp_round(path, state, row, directory, recapture_sides):
            return False
        recapture_sides = [side for side in recapture_sides
                           if side in row.get('targets', {})]
        if recapture_sides:
            motion_errors = {}
            for side in recapture_sides:
                try:
                    move_assigned_side(path, state, row, directory, 'grasp', side)
                except Exception as exc:
                    motion_errors[side] = str(exc)
                    print(f'[recapture grasp {side}] FAILED: {exc}', flush=True)
            if motion_errors:
                record_skipped_targets(path, state, row, 'recapture_grasp_motion', motion_errors)
            # Preserve the successful side's existing cutting receipt when a
            # retried side succeeds and the per-side map was newly created.
            if 'grasp_motion' in row['results'] and preserved_cut_receipts:
                by_side = row['results'].setdefault('grasp_motion_by_side', {})
                by_side.update(preserved_cut_receipts)
                row['results']['grasp_motion'] = dict(by_side)
        atomic_json(path, state)
    if 'camera_motion' not in row['results'] and not recapture_sides:
        moved = (move_surviving_sides(path, state, row, directory, 'camera', automatic=True)
                 if automatic else move_surviving_sides(path, state, row, directory, 'camera'))
        if not moved:
            return False
        atomic_json(path, state)
    if 'grasp_motion' not in row['results']:
        captured = (capture_round(path, state, row, active_sides(row), automatic=True)
                    if automatic else capture_round(path, state, row, active_sides(row)))
        if not captured:
            return False
        fine_ok = (fine_round(path, state, row, directory, active_sides(row), automatic=True)
                   if automatic else fine_round(path, state, row, directory, active_sides(row)))
        if not fine_ok:
            return False
        grasp_ok = (grasp_round(path, state, row, directory, active_sides(row), automatic=True)
                    if automatic else grasp_round(path, state, row, directory, active_sides(row)))
        if not grasp_ok:
            return False
        print('[move-grasp] fine + grasp complete for surviving assigned side(s); '
              'approaching cutting poses', flush=True)
        moved = (move_surviving_sides(path, state, row, directory, 'grasp', automatic=True)
                 if automatic else move_surviving_sides(path, state, row, directory, 'grasp'))
        if not moved:
            return False
    atomic_json(path, state)
    active = active_sides(row)
    skipped = ','.join(sorted(row.get('skipped_targets', {})))
    suffix = f'; skipped side(s): {skipped}' if skipped else ''
    print('READY_TO_CUT: '+','.join(active)+' arm(s) reached cutting poses'+suffix+'.', flush=True)
    for side, item in row.get('skipped_targets', {}).items():
        print(f'FAILED_TARGET: {side} branch {item.get("branch_id")} '
              f'reason={item.get("reason", "unspecified")}', flush=True)
    if automatic:
        print('AUTOMATIC_CUT_PENDING: sending triple-cut for surviving side(s); '
              'failed side(s) remain skipped without recapture.', flush=True)
    else:
        print('Next: bash workflow.sh close both '
              '(only surviving assigned side(s) will move)', flush=True)
        print('close both performs close -> reopen 0.009 -> close -> reopen 0.009 -> close. '
              'Confirm severance visually; separate open both is unnecessary.', flush=True)
        if row.get('skipped_targets'):
            print('Then: bash workflow.sh dual-next --skip-round '
                  '(records surviving side(s) as cut_recorded and failed side(s) '
                  'as skipped_uncut)', flush=True)
        else:
            print('Then: bash workflow.sh dual-next --manual-cut', flush=True)
            print('After close both, plain bash workflow.sh dual-next verifies the '
                  'completed cut-cycle receipt; next camera motion opens fully.', flush=True)
        print('After that, run bash workflow.sh dual-run '
              'for the next round. No automatic close was sent.', flush=True)
    return True


def collect_fine_attempt(capture, side, error, task):
    """Keep paths and compact diagnostics for a failed fine-to-Grasp handoff."""
    capture = Path(capture).resolve() if capture else None
    message = error.lower()
    if 'fine_empty_segmentation' in message:
        stage = 'fine_3d_segmentation_empty'
    elif 'fine_no_valid_depth' in message or 'valid depth' in message:
        stage = 'fine_depth_validation'
    elif 'fine candidate' in message or 'coarse target' in message or 'match' in message:
        stage = 'fine_coarse_target_matching'
    elif 'depth points' in message or 'score >' in message:
        stage = 'fine_grasp_input_thresholds'
    elif 'return code' in message or 'exit status' in message or 'subprocess' in message:
        stage = 'fine_inference_or_export'
    else:
        stage = 'fine_to_grasp_handoff_validation'
    record = {'side': side, 'failure_stage': stage, 'error': error,
              'capture': str(capture) if capture else None, 'outputs': []}
    if capture is None or not capture.is_dir():
        return record
    import numpy as np
    from PIL import Image
    output_root = capture/'three_view_pretrain_3d'
    for candidate in sorted(output_root.glob('*/graspgenx_input')):
        scene = candidate/'01'
        item = {'directory': str(candidate), 'raw_rgb': str(capture/'rgb_original.png'),
                'fine_rgb': str(scene/'rgb.png'),
                'rgb_heatmap_overlay': str(candidate/'seg_3d_overlay.png'),
                'summary': None, 'regions': [], 'valid_depth_points': {},
                'coarse_center_distances_m': {}}
        summary_path = candidate.parent/'summary.json'
        if summary_path.is_file():
            summary = read(summary_path)
            item['summary'] = str(summary_path)
            item['heatmap_stats'] = [
                {key: view.get(key) for key in (
                    'view', 'raw_positive_heatmap_pixels', 'green_positive_heatmap_pixels',
                    'filtered_positive_heatmap_pixels',
                    'projected_2d_regions_before_candidate_score_filter',
                    'projected_2d_regions', 'min_candidate_score')}
                 for view in summary.get('views', [summary])]
        from fine_capture import candidate_score_rejection
        rejection = candidate_score_rejection(candidate)
        if rejection:
            item['score_rejection'] = rejection
            record['failure_stage'] = rejection['failure_stage']
            record['reason'] = rejection['reason']
        scores_path = candidate/'candidate_region_scores.json'
        metadata_path = scene/'meta_data.json'
        seg_path, depth_path, xyz_path = scene/'seg.png', scene/'depth.npy', candidate/'xyz.npy'
        if scores_path.is_file():
            scores = read(scores_path)
            item['regions'] = scores.get('regions', [])
            item['connectivity_3d'] = scores.get('connectivity_3d', {})
        if all(path.is_file() for path in (metadata_path, seg_path, depth_path, xyz_path)):
            metadata = read(metadata_path)
            labels = np.asarray(Image.open(seg_path))
            depth = np.load(depth_path)
            xyz = np.load(xyz_path)
            for name, label in metadata.get('label_map', {}).items():
                valid = (labels == int(label)) & np.isfinite(depth) & (depth > 0) \
                    & np.isfinite(xyz).all(axis=2)
                points = xyz[valid]
                item['valid_depth_points'][name] = int(len(points))
                if len(points):
                    if scores.get('frame') == 'camera_optical':
                        transform = np.asarray(metadata['camera_pose'], dtype=float)
                        points = points@transform[:3,:3].T+transform[:3,3]
                    center = np.median(points, axis=0)
                    item['coarse_center_distances_m'][name] = float(np.linalg.norm(
                        center-np.asarray(task['center_xyz_base'], dtype=float)))
        binding = candidate/'branch_binding.json'
        if binding.is_file():
            item['selected_binding'] = read(binding)
        record['outputs'].append(item)
    diagnostic_path = capture/'fine_attempt_diagnostics.json'
    atomic_json(diagnostic_path, record)
    record['diagnostics_file'] = str(diagnostic_path)
    return record


def bind_fine_input(source, destination, task):
    """Bind the best-scoring fine region near its coarse branch for GraspGenX."""
    import numpy as np
    from PIL import Image
    source, destination = Path(source), Path(destination)
    meta = read(source/'01/meta_data.json')
    if meta.get('camera_pose_frame') != 'link_b0_base':
        raise ValueError('Fine capture lacks calibrated camera-to-base transform')
    scores = read(source/'candidate_region_scores.json')
    xyz = np.load(source/'xyz.npy')
    labels = np.asarray(Image.open(source/'01/seg.png'))
    depth = np.load(source/'01/depth.npy')
    if xyz.shape != labels.shape+(3,) or depth.shape != labels.shape:
        raise ValueError('Fine XYZ, depth and segmentation are not pixel aligned')
    transform = np.asarray(meta['camera_pose'], dtype=float)
    if transform.shape != (4,4) or not np.isfinite(transform).all():
        raise ValueError('Invalid fine camera extrinsics')
    minimum_model_points = int(os.environ.get('GRASPGENX_MIN_OBJ_POINTS', '21'))
    if minimum_model_points < 21:
        raise ValueError('GRASPGENX_MIN_OBJ_POINTS must be at least 21 for K=20 outlier filtering')
    score_by_label = {
        int(item['label_id']): float(item.get('aggregate_score', item.get('score', 0.0)))
        for item in scores.get('regions', [])
    }
    score_by_label.update({int(label): float(score) for label, score in scores.get('scores', {}).items()})
    region_by_label = {
        int(item['label_id']): item for item in scores.get('regions', [])
        if isinstance(item, dict) and 'label_id' in item
    }
    image_height, image_width = labels.shape
    image_cx = (float(image_width) - 1.0) / 2.0
    image_cy = (float(image_height) - 1.0) / 2.0

    def image_center_details(label):
        """Return the region centre and normalized distance to the fine view centre."""
        row = region_by_label.get(int(label), {})
        center = None
        bbox = row.get('bbox_xyxy')
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            try:
                x0, y0, x1, y1 = (float(value) for value in bbox)
                center = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
            except (TypeError, ValueError):
                center = None
        if center is None:
            peak = row.get('peak_pixel_xy')
            if isinstance(peak, (list, tuple)) and len(peak) == 2:
                try:
                    center = (float(peak[0]), float(peak[1]))
                except (TypeError, ValueError):
                    center = None
        if center is None:
            return None, None
        x, y = center
        # Normalize by image dimensions so the value is comparable if a fine
        # capture is later produced at a different resolution.
        distance = math.hypot((x - image_cx) / max(float(image_width), 1.0),
                              (y - image_cy) / max(float(image_height), 1.0))
        return [x, y], float(distance)

    candidates = []
    for name, label in meta['label_map'].items():
        mask = (labels == int(label)) & (depth > 0) & np.isfinite(xyz).all(axis=2)
        points = xyz[mask]
        if len(points) < minimum_model_points: continue
        score = score_by_label.get(int(label), 0.0)
        if score <= 0.28: continue
        if scores.get('frame') == 'camera_optical':
            points = points@transform[:3,:3].T+transform[:3,3]
        elif scores.get('frame') != 'link_b0_base':
            raise ValueError('Unknown fine XYZ coordinate frame')
        image_center_xy, image_center_distance = image_center_details(label)
        candidates.append({'label': name, 'id': int(label), 'points': len(points),
                           'score': score,
                           'center_xyz_base': np.median(points,axis=0).tolist(),
                           'peak_pixel_xy': region_by_label.get(int(label), {}).get('peak_pixel_xy'),
                           'bbox_xyxy': region_by_label.get(int(label), {}).get('bbox_xyxy'),
                           'image_center_xy': image_center_xy,
                           'image_center_distance': image_center_distance})
    if not candidates:
        raise ValueError(f'No fine region with score > 0.28 and at least {minimum_model_points} '
                         'valid depth points is available for GraspGenX')
    match_radius = float(os.environ.get('FINE_COARSE_MATCH_RADIUS_M', '0.08'))
    for candidate in candidates:
        candidate['coarse_match_distance_m'] = float(
            np.linalg.norm(np.asarray(candidate['center_xyz_base'])
                           - np.asarray(task['center_xyz_base']))
        )
    selected, distance = choose_fine_label(
        candidates, task['center_xyz_base'], task.get('other_branch_centers_base', ()),
        max_distance_m=match_radius)
    shutil.copytree(source, destination)
    meta['label_map'] = {selected['label']: selected['id']}
    selection_mode = selected.get('_fine_match_mode', 'nearest_coarse_ownership')
    fallback_reason = selected.get('_fine_match_fallback_reason')
    meta['dual_branch_binding'] = {'branch_id': task['branch_id'], 'side': task['side'],
                                  'selection': 'fine image centre, then score within coarse ownership',
                                  'selection_mode': selection_mode,
                                  'selection_fallback_reason': fallback_reason,
                                  'candidate_score': selected['score'],
                                  'candidate_depth_points': selected['points'],
                                  'candidate_image_center_xy': selected.get('image_center_xy'),
                                  'candidate_image_center_distance': selected.get('image_center_distance'),
                                  'coarse_match_distance_m': distance,
                                  'max_coarse_match_distance_m': match_radius}
    atomic_json(destination/'01/meta_data.json',meta)
    keep = np.where(labels == selected['id'], labels, 0).astype(np.uint8)
    Image.fromarray(keep).save(destination/'01/seg.png')
    Image.fromarray(keep).save(destination/'seg_3d.png')
    atomic_json(destination/'branch_binding.json',dict(
        meta['dual_branch_binding'], selected_object=selected,
        candidate_match_distances_m={x['label']: x['coarse_match_distance_m'] for x in candidates},
        candidate_image_center_distances={x['label']: x.get('image_center_distance') for x in candidates}))
    print(f"{task['side']} branch {task['branch_id']}: fine object {selected['label']}, "
          f"score={selected['score']:.3f}, depth_points={selected['points']}, "
          f"match={distance*1000:.1f}mm, selection={selection_mode}", flush=True)
    if fallback_reason:
        print(f"{task['side']} branch {task['branch_id']}: fine/coarse fallback: "
              f"{fallback_reason}", flush=True)


def candidates_for_grasp(data, side):
    if data.get('frame') != 'link_b0_base' or data.get('pose_format') != 'xyz_wxyz':
        raise ValueError('Grasp poses must use link_b0_base and xyz_wxyz')
    from dual_targets import valid_pose
    group = side+'_wrist_roll_flange'
    expected = 'link_l7_wrist_roll' if side == 'left' else 'link_r7_wrist_roll'
    if data.get('flange_links',{}).get(group) != expected:
        raise ValueError('Grasp flange frame mismatch')
    if not data.get('active_tcp_profiles',{}).get(side):
        raise ValueError('Missing '+side+' scissors TCP calibration')
    units = data.get(group,{})
    if not units:
        raise ValueError('GRASP_NO_CANDIDATES: '+side+
                         ' exported zero cutting poses after Grasp generation/filtering; '
                         'motion IK has not been attempted')
    if len(units) != 1:
        raise ValueError('Expected exactly one bound branch in grasp result')
    entries = next(iter(units.values()))
    grasp_name = next(iter(units))
    sources = data.get('candidate_sources', {}).get(grasp_name, {})
    alternatives = []
    for key, pose in entries.items():
        number = int(key.rsplit('_candidate_', 1)[1])
        candidate = {'candidate': number, 'pose': valid_pose(pose)}
        angle = sources.get(f'candidate_{number}', {}).get('capture_wrist_rotation_deg')
        if angle is not None:
            candidate['capture_wrist_rotation_deg'] = float(angle)
        alternatives.append(candidate)
    if not alternatives: raise ValueError('Empty grasp candidates')
    return sorted(alternatives,key=lambda x:x['candidate'])


def move(kind, path, state, row, directory, plan_only, target_sides=None, reset_state=True):
    selected_sides = list(row.get('targets', {})) if target_sides is None else [
        side for side in target_sides if side in row.get('targets', {})]
    if not selected_sides:
        raise ValueError('No assigned sides remain for '+kind+' motion')
    if kind == 'grasp':
        if target_sides is None:
            require_all_sides(row, 'grasp')
        else:
            missing = [side for side in selected_sides
                       if side not in row['results'].get('grasp', {})]
            if missing:
                raise ValueError('Missing successful grasp for '+','.join(missing))
    targets = {}
    for side in selected_sides:
        task = row['targets'][side]
        target = dict(task)
        if kind == 'camera': target['candidates'] = task['camera_candidates']
        else:
            if fine_digest(row['results']['fine'][side]) != row['results']['fine_sha256'][side]:
                raise ValueError('Bound fine input changed; regenerate this branch result')
            receipt = row['results']['grasp'][side]
            data = validate_grasp_receipt(receipt, row['results']['fine'][side])
            target['candidates'] = candidates_for_grasp(data,side)
            target['active_tcp_profile'] = data['active_tcp_profiles'][side]
        targets[side] = target
    # Side retries need independent request/report files.  Reusing the paired
    # filenames would overwrite the first successful side's report and make
    # its saved request hash unverifiable.
    suffix = '' if target_sides is None else '_'+'_'.join(selected_sides)
    request = directory/(kind+suffix+'_request.json')
    report = directory/(kind+suffix+('_plan' if plan_only else '_motion')+'.json')
    environment_cloud = None
    if kind == 'camera' and os.environ.get('DUAL_USE_ENVIRONMENT', '0').strip().lower() in ('1', 'true', 'yes'):
        marker = STATE_ROOT / 'latest_cleanup.txt'
        if marker.is_file():
            candidate = Path(marker.read_text().strip()) / 'cloud_cleaned.ply'
            if candidate.is_file():
                environment_cloud = str(candidate)
    atomic_json(request, {'source':kind, 'coarse':state['coarse'], 'targets':targets,
                          'environment_cloud': environment_cloud})
    if not plan_only:
        # Clear downstream receipts before a new motion attempt can fail.
        if reset_state and kind == 'camera': row['results'].clear()
        elif reset_state:
            for name in ('grasp_motion','grasp_motion_by_side','closed','cut_cycles','opened'):
                row['results'].pop(name,None)
        atomic_json(path,state)
    runner = Path(os.environ['GRASPGENX_ROOT'])/'scripts/ee_pose/move_dual_branch_rrt.py'
    # Every queued camera/grasp move uses the fast discrete trunk bank and
    # paired 7DoF arm API.  Do not inherit a stale shell setting that silently
    # switches this path to the 10DoF whole-body sampler.
    motion_env = dict(os.environ)
    motion_env['DUAL_PLANNING_MODE'] = 'trunk_candidates'
    motion_env['DUAL_PATH_MODE'] = 'direct_ik'
    if kind == 'camera' and motion_env.get('DUAL_USE_ENVIRONMENT', '0').strip().lower() in ('1', 'true', 'yes'):
        avoidance_urdf = motion_env.get('CAMERA_AVOIDANCE_URDF_PATH')
        if not avoidance_urdf:
            raise ValueError('Camera avoidance requires CAMERA_AVOIDANCE_URDF_PATH')
        if not Path(avoidance_urdf).is_file():
            raise ValueError(f'Camera avoidance URDF is not readable: {avoidance_urdf}')
        # The reduced collision geometry is only for the camera approach
        # planner.  Grasp/cutting requests keep the normal calibrated model.
        motion_env['WHOLE_BODY_URDF_PATH'] = str(Path(avoidance_urdf).resolve())
    try:
        subprocess.run([sys.executable,str(runner),'PLAN' if plan_only else 'MOVE',
                        '--request',str(request),'--report',str(report)],
                       check=True, env=motion_env)
    except subprocess.CalledProcessError as exc:
        # Use only the matching receipt, never a prior attempt's report.
        # Preserve the actual planner error in per-side failures/archives.
        try:
            failed = read(report)
        except (OSError, ValueError):
            failed = {}
        if (failed.get('request_sha256') == digest(request)
                and failed.get('status') == 'failed' and failed.get('error')):
            raise ValueError(f'{kind} motion failed for {",".join(selected_sides)}: '
                             f'{failed["error"]}; report={report}') from exc
        raise
    result = read(report)
    if result['request_sha256'] != digest(request) or result.get('executed') != (not plan_only):
        raise ValueError('Motion report does not match this request')
    if not plan_only:
        key = kind+'_motion'
        if target_sides is None:
            row['results'][key] = str(report)
        else:
            by_side = row['results'].setdefault(key+'_by_side', {})
            for side in selected_sides:
                by_side[side] = str(report)
            row['results'][key] = dict(by_side)
    print('Motion report: '+str(report))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('dual-plan','dual-status','dual-next','dual-run','dual-auto-run','move-camera','capture','fine','grasp','move-grasp','close','open'))
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--manual-cut', action='store_true',
                        help='Advance one round without commands: record an external cut if grasp_motion '
                             'succeeded, otherwise record the round as skipped/uncut')
    parser.add_argument('--skip-round', action='store_true',
                        help='Alias for --manual-cut when intentionally skipping an unavailable round')
    parser.add_argument('--inspect-only', action='store_true', help='Advance without cutting and record skipped_uncut')
    recapture_options = parser.add_mutually_exclusive_group()
    recapture_options.add_argument('--recapture', action='store_true',
                        help='dual-run: retry failed sides while keeping already reached sides')
    recapture_options.add_argument('--recapture-all', action='store_true',
                        help='dual-run: restart every assigned side at camera motion; archive previous results')
    args = parser.parse_args()
    if args.inspect_only and (args.mode != 'dual-next' or args.manual_cut or args.skip_round):
        parser.error('--inspect-only requires dual-next and cannot confirm cutting')
    if args.plan_only and args.mode not in ('move-camera','move-grasp'):
        parser.error('--plan-only is only for motion planning')
    if (args.recapture or args.recapture_all) and args.mode != 'dual-run':
        parser.error('--recapture/--recapture-all are only for dual-run')
    if (args.manual_cut or args.skip_round) and args.mode != 'dual-next':
        parser.error('--manual-cut/--skip-round is only for dual-next')
    if args.manual_cut and args.skip_round:
        parser.error('choose only one of --manual-cut or --skip-round')
    if args.mode == 'dual-status':
        path,state = queue()
        status(path,state)
        return
    STATE_ROOT.mkdir(parents=True,exist_ok=True)
    with (STATE_ROOT/'.dual-workflow.lock').open('a') as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: raise ValueError('Another paired workflow step is still running')
        if args.mode == 'dual-plan':
            path,state = create_queue();status(path,state);return
        if args.mode == 'dual-auto-run':
            path,state = queue()
            run_automatic_queue(path, state)
            return
        path,state = queue(create=args.mode=='move-camera')
        index = state['active_round']
        auto_recapture = False
        if index >= len(state['rounds']):
            if args.mode == 'dual-run':
                retry = next((i for i, item in enumerate(state['rounds'])
                              if item.get('completion', {}).get('outcome') == 'skipped_uncut'), None)
                if retry is not None:
                    state['active_round'] = retry
                    # Reopen only the failed round. run_round_until_cut will
                    # restore skipped targets and retry their camera/fine/grasp
                    # stages; successful rounds remain recorded.
                    state['rounds'][retry].pop('completion', None)
                    atomic_json(path, state)
                    print(f'Resuming failed round {retry+1}; successful rounds remain closed.', flush=True)
                    index = retry
                    auto_recapture = True
                else:
                    raise ValueError('Queue complete; all rounds already recorded successfully')
            else:
                raise ValueError('Queue complete; collect a new plant before dual-plan')
        row = state['rounds'][index]
        sides = list(row['targets'])
        directory = path.parent/f'round_{index+1:02d}'
        directory.mkdir(exist_ok=True)
        if args.mode == 'dual-next':
            advance_round(path, state, manual_cut=(args.manual_cut or args.skip_round), inspection=args.inspect_only)
        elif args.mode == 'dual-run':
            if args.plan_only:
                parser.error('--plan-only is not supported for dual-run; use move-camera/move-grasp --plan-only')
            # A round with one surviving side continues as a single-arm round.
            # If every assigned side fails, keep the queue on this round so the
            # operator can inspect it and explicitly choose --skip-round.
            while True:
                completed = run_round_until_cut(path, state, row, directory,
                                                args.recapture or auto_recapture,
                                                recapture_all=args.recapture_all)
                if completed:
                    break
                print('ROUND_BLOCKED: no assigned side reached a cutting pose; '
                      'no close/open command was sent.', flush=True)
                print('Inspect the saved failure, then run '
                      'bash workflow.sh dual-next --skip-round if this round is '
                      'unavailable; rerun '
                      'bash workflow.sh dual-run afterwards.', flush=True)
                status(path, state)
                return
            status(path, state)
            return
        elif args.mode in ('move-camera','move-grasp'):
            move('camera' if args.mode=='move-camera' else 'grasp',path,state,row,directory,args.plan_only)
        elif args.mode == 'capture':
            require_stage(row,'camera_motion')
            invalidate_from(row, 'capture')
            atomic_json(path,state)
            capture_round(path, state, row, sides)
        elif args.mode == 'fine':
            require_all_sides(row,'capture')
            invalidate_from(row, 'fine')
            atomic_json(path,state)
            fine_round(path, state, row, directory, sides)
        elif args.mode == 'grasp':
            require_all_sides(row,'fine')
            invalidate_from(row, 'grasp')
            atomic_json(path,state)
            grasp_round(path, state, row, directory, sides)
        else:
            actuate_round_grippers(args.mode, path, state, row, directory)
        atomic_json(path,state)
        status(path,state)


if __name__ == '__main__':
    try: main()
    except (ValueError,KeyError,OSError,subprocess.CalledProcessError) as exc:
        raise SystemExit('Dual workflow stopped: '+str(exc))
