"""Run the laboratory front-facing plant sequence with the AGX pruning queue."""
import argparse
import os
from pathlib import Path
import subprocess

from automatic_plant import (
    STATE_ROOT, check_vlm_service, latest_no_target_report,
    pending_current_queue, read_json, run_workflow,
)


def prune_plant(profile):
    camera = Path(os.environ["CAMERA_SCHEDULE_ROOT"])
    run_workflow("lab-small-plant-discover", "SCAN_HEAD_FOR_MULTI_PLANT")
    session = (camera / "multi_plant_runs/LATEST").resolve(strict=True)
    run_workflow("lab-small-plant-approach", str(session), "MOVE_BASE_TO_SELECTED_PLANT")
    run_workflow("four-view", str(session))
    capture = Path((STATE_ROOT / "latest_four_view.txt").read_text().strip()).resolve(strict=True)
    os.environ["PRUNING_COARSE_SOURCE"] = str(capture)
    try:
        run_workflow("coarse", profile)
    except subprocess.CalledProcessError:
        report = latest_no_target_report()
        if report and (
            read_json(report.parents[2] / "capture.json").get("resolved_source") == str(capture)
        ):
            print(f"本株粗定位没有可用目标，记录已保存：{report}", flush=True)
            return
        raise
    coarse = Path((STATE_ROOT / "latest_coarse.txt").read_text().strip()).resolve(strict=True)
    if read_json(coarse.parent / "capture.json").get("resolved_source") != str(capture):
        raise RuntimeError("本株粗定位记录与刚拍的四视角不一致")
    run_workflow("dual-plan")
    queue = read_json(STATE_ROOT / "latest_dual.json")["state"]
    if Path(read_json(Path(queue))["coarse"]).resolve() != coarse:
        raise RuntimeError("本株队列与刚完成的粗定位不一致")
    run_workflow("dual-auto-run")
    if pending_current_queue({"queue_state": queue}):
        raise RuntimeError(f"本株队列仍有未处理项：{queue}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plants", type=int, choices=(1, 2), default=1,
                        help="1 = 正前方一株；2 = 第一株结束后原地左转再做第二株")
    profiles = parser.add_mutually_exclusive_group()
    for name in ("original", "fast"):
        profiles.add_argument(f"--coarse-{name}", dest="profile", action="store_const", const=name)
    args = parser.parse_args()
    profile = "--coarse-" + (args.profile or "original")
    os.environ.pop("DUAL_USE_ENVIRONMENT", None)
    run_workflow("network-check", "--require-camera")
    check_vlm_service()
    run_workflow("travel-stow")
    for index in range(args.plants):
        if index:
            run_workflow("fixed-turn", "turn-left-90", "FIXED_TURN_STANDALONE")
        print(f"实验室植株 {index + 1}/{args.plants}", flush=True)
        prune_plant(profile)
        run_workflow("travel-stow")


if __name__ == "__main__":
    main()
