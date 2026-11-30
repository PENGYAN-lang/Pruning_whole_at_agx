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

### Coarse VLM profiles

The profile switch applies only to the six-view coarse VLM stage. It is
request-local, so it does not change the resident model, fine VLM, GraspGenX,
TCPs, IK, collision model, stow pose, or cached motion paths.

`--coarse-original` is the accuracy-first/original profile and is the default:

```bash
bash workflow.sh coarse --coarse-original
bash workflow.sh auto-plant --coarse-original
```

It uses coarse-view batch `1`, inference batch `2`, up to `12` predictions,
relative-score threshold `0.001`, rescue joint-confidence threshold `0.25`,
and color-jump threshold `0.05`.

`--coarse-fast` is the measured accelerated profile:

```bash
bash workflow.sh coarse --coarse-fast
bash workflow.sh auto-plant --coarse-fast
bash workflow.sh auto-plant --six-view-v2 --coarse-fast
bash workflow.sh auto-plant --plants 2 --move-between-plants --coarse-fast
```

It uses coarse-view batch `2`, inference batch `8`, up to `8` predictions,
relative-score threshold `0.05`, rescue joint-confidence threshold `0.20`,
and color-jump threshold `0.15`. The accelerated profile reduces coarse-stage
work; it does not alter the fine-stage accuracy settings. Do not pass both
profile flags in one command.

The greenhouse workflow uses fixed V1/V2 six-view poses:

```bash
bash workflow.sh greenhouse-six-view       # greenhouse V1
bash workflow.sh greenhouse-six-view_v2    # greenhouse V2
```

The laboratory small-plant workflow first uses head-camera YOLO discovery and
base approach, then the four-view YOLO/MobileSAM/depth-completion mask planner.
It does not replace the greenhouse six-view commands and does not replace the
AGX final candidate-trunk/dual-arm motion code:

```bash
bash workflow.sh lab-small-plant --coarse-original
bash workflow.sh lab-small-plant --coarse-fast
```

In laboratory mode, `bash workflow.sh four-view` is the dynamic small-plant
front end. It performs a fresh head-camera framing, selects the visible plant
and pot, builds the YOLO/MobileSAM/depth-completed plant/pot mask, extends the
plant envelope to the four view targets, then moves the arms, captures the four
views, and fuses them. It is not the greenhouse fixed six-view sequence. The
head framing and mask generation are performed by
`auto_dual_arm_four_view_2mm.py`; the later coarse/fine, GraspGenX, dual-arm,
and stow stages remain the AGX workflow.

The two laboratory chassis stages are also exposed directly through
`workflow.sh`:

```bash
bash workflow.sh lab-small-plant-discover SCAN_HEAD_FOR_MULTI_PLANT
bash workflow.sh lab-small-plant-approach LATEST MOVE_BASE_TO_SELECTED_PLANT
```

`auto-plant` is the greenhouse fixed-six-view automatic workflow. It does not
mean the laboratory workflow. Laboratory runs use `lab-small-plant`; its
`--coarse-original` and `--coarse-fast` flags select the same two coarse VLM
profiles after the head approach and four-view fusion.

After its four-view fusion, the same AGX `coarse`, `clean-cloud`, `dual-plan`,
`dual-run`, GraspGenX, close/next, and stow stages are used. The head discovery
and four-view front end is therefore selected by the laboratory wrapper, while
the cutting pipeline remains the AGX version.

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
# Dynamic laboratory four-view: head framing -> plant/pot mask -> four views.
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
