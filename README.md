# Pruning_whole at agx

This repository is a source snapshot of the AGX offline tomato-pruning system.

It combines the current working trees for:

- `pruning/`: VLM, fine-stage, GraspGenX handoff, dual-arm workflow, automatic plant and row workflows.
- `Pruning_GraspGenX/`: grasp generation and motion candidate integration used by the pruning workflow.
- `camera_schedule/`: AGX camera capture, six-view fusion, calibration, dual-arm motion, stow, and chassis transition code.

The snapshot intentionally excludes experiment captures, point clouds, run logs, model/checkpoint weights, virtual environments, caches, and generated archives. Those files remain on the AGX SSD and are not needed to review or reproduce the source layout.

The code was copied from the current working trees without changing those original directories. Review hardware-specific IPs, calibration paths, RobotLib versions, and local model paths before running on another machine.

## AGX command entry points

From the AGX checkout:

```bash
cd /mnt/nova_ssd/offline_pruning_from_g32/pruning
source activate_agx.sh
PRUNING_PORT=8766 bash workflow.sh service
```

Run the network/camera preflight, then the normal single-plant sequence:

```bash
bash workflow.sh network-check --require-camera
bash workflow.sh greenhouse-six-view
bash workflow.sh coarse
bash workflow.sh dual-run
```

The individual stages remain available for diagnosis and manual recovery:
`greenhouse-six-view`, `greenhouse-six-view_v2`, `coarse`, `fine left|right`,
`grasp left|right`, `dual-plan`, `dual-status`, `dual-run`, `dual-next`, and
`stow`.

The automatic entry points use the same current AGX code path:

```bash
bash workflow.sh auto-plant
bash workflow.sh auto-plant --six-view-v2
bash workflow.sh auto-plant --plants 2 --move-between-plants
bash workflow.sh auto-plant-avoidance --plants 2 --move-between-plants
bash workflow.sh auto-plant-row-right --plants 8
bash workflow.sh auto-plant-row-left --plants 8
```

The default coarse VLM profile is the original-parameter profile. To select the
measured accelerated coarse profile for one run, add `--coarse-fast` to the
coarse or automatic command. To explicitly request the original profile, use
`--coarse-original`. Fine-stage inference keeps its accuracy-oriented settings
independent of this coarse-profile switch.

The avoidance workflow is opt-in. It inserts the clean-cloud/environment handoff
for the camera-motion stages; the normal automatic commands keep the default
non-environment-planning path.

## Laboratory small-plant mode

For the laboratory's smaller plants, the existing head-camera mission helpers
can be used before the AGX pruning workflow:

```bash
cd /mnt/nova_ssd/offline_pruning_from_g32/camera_schedule
source /mnt/nova_ssd/offline_pruning_from_g32/activate_agx.sh

# Head YOLO discovery, choose the nearest visible plant, and save a session.
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True \
CUDA_VISIBLE_DEVICES="${GPU:-0}" \
python3 multi_plant_mission.py discover \
  --confirm SCAN_HEAD_FOR_MULTI_PLANT
SESSION=$(readlink -f multi_plant_runs/LATEST)

# Move the chassis in two visual/odometry steps. This command only performs
# the head-discovery approach; it does not replace AGX dual-arm planning.
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True \
CUDA_VISIBLE_DEVICES="${GPU:-0}" \
python3 multi_plant_mission.py approach "$SESSION" \
  --confirm MOVE_BASE_TO_SELECTED_PLANT
```

After approach, run the AGX small-plant capture and pruning path from the
`pruning` directory. The four-view head/YOLO/MobileSAM mask planner is exposed
separately by `camera_schedule/robot_ops.sh four-view-autonomous`; it produces
the four flange camera targets and fused cloud, while the subsequent fine,
GraspGenX and dual-arm motion remain the AGX final implementation.

```bash
cd /mnt/nova_ssd/offline_pruning_from_g32/pruning
source activate_agx.sh
bash workflow.sh network-check --require-camera
bash workflow.sh four-view
bash workflow.sh coarse
bash workflow.sh clean-cloud
bash workflow.sh dual-plan
bash workflow.sh dual-run
# If an operator must close the successful side manually:
bash workflow.sh close both
bash workflow.sh dual-next --manual-cut
bash workflow.sh dual-run
# Re-run only when the workflow explicitly reports recapture is needed:
bash workflow.sh dual-run --recapture-all
bash workflow.sh stow
```

For a complete plant, use `bash workflow.sh auto-plant`. For two laboratory
plants with the existing AGX chassis transition, use
`bash workflow.sh auto-plant --plants 2 --move-between-plants`. These commands
keep the AGX final stow and candidate-trunk/dual-arm motion path; the head
discovery and small-plant four-view stage are an upstream laboratory option.
