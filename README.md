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
bash workflow.sh dual-plan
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

The profile switch applies to coarse VLM inference after either laboratory four-view or greenhouse six-view fusion. It is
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

## 实验室拍摄：正前方一株，原地左转后第二株

在 AGX 的 `/mnt/nova_ssd/offline_pruning_from_g32/pruning` 目录操作。每个终端先执行 `source activate_agx.sh`。VLM 服务已就绪时直接使用终端二。

```bash
# 终端一，启动常驻推理服务
PRUNING_PORT=8766 bash workflow.sh service

# 终端二，两条命令任选一条
bash workflow.sh lab-small-plant --plants 2 --coarse-original
bash workflow.sh lab-small-plant --plants 2 --coarse-fast
```

每株先用头部 YOLO 检测盆栽，按服务器原版综合评分择优：检测置信度加上框面积占比奖励，再扣除水平和竖直偏心角。若拍摄时希望只在覆盖车头正前方的检测框中选最居中的，可在实验室命令前加 `AGX_LAB_FRONT_PLANT=1`。摆拍时将目标对准车头，两盆在头部画面中尽量错开。较远时先到约 0.90 m，重新定位后到约 0.46 m。近距离直接一段到约 0.46 m。四视角复用到位复核的同一株和头部 RGB-D，用 YOLO、MobileSAM 和深度补全冠层边界，以植株中心向外取四条射线，近侧两个拍摄目标按边缘外 9 cm、侧面两个按 10 cm 生成。腕部拍四张，在 AGX 沿用大棚的先融合后清理模式。

两档共用同一套 AGX 精定位、GraspGenX、候选腰腿与双臂运动、剪切和收臂。每株调用 `dual-auto-run` 跑完整个队列，可剪的一侧继续，失败侧留记录，自动模式不重拍。当前四视角粗定位明确返回无目标时跳过本株。第一株完成并通过 `travel-stow` 后原地执行一次左转 90°（与大棚换株共用 86.1° 里程计目标），第二株从头部定位重新开始。第二株结束后收臂停车。单株命令省略 `--plants 2`：

```bash
bash workflow.sh lab-small-plant --coarse-original
bash workflow.sh lab-small-plant --coarse-fast
```

**实验室分步命令**（可替代上述自动命令）：

```bash
bash workflow.sh network-check --require-camera
bash workflow.sh travel-stow
bash workflow.sh lab-small-plant-discover SCAN_HEAD_FOR_MULTI_PLANT
bash workflow.sh lab-small-plant-approach LATEST MOVE_BASE_TO_SELECTED_PLANT
bash workflow.sh four-view "$PWD/../camera_schedule/multi_plant_runs/LATEST"
# 本株选一个粗定位档位。仅在 coarse 成功且有新目标时继续 dual-plan。
PRUNING_REQUIRE_FRESH_SIX_VIEW=1 bash workflow.sh coarse --coarse-original
# PRUNING_REQUIRE_FRESH_SIX_VIEW=1 bash workflow.sh coarse --coarse-fast
bash workflow.sh dual-plan
bash workflow.sh dual-status
bash workflow.sh dual-auto-run
bash workflow.sh travel-stow
# 仅第一株结束后执行；转完重复 discover 至 travel-stow。
bash workflow.sh fixed-turn turn-left-90 FIXED_TURN_STANDALONE
```

`four-view` 从已接近的植株动态生成四个视角。大棚的固定六视角分别用 `greenhouse-six-view`、`greenhouse-six-view_v2`；大棚自动命令为 `auto-plant`、`auto-plant --six-view-v2`，都支持 `--coarse-original` 和 `--coarse-fast`。实验室两株的换株动作只做一次原地左转，随后依据第二株的视觉距离接近。

人工逐组时以 `dual-run` 执行当前组，用 `dual-status` 查看哪侧到达。可用 `dual-run --recapture` 仅重试失败侧；确认已人工剪切后用 `dual-next --manual-cut` 记录并前进，整组无可剪目标时用 `dual-next --skip-round`。默认自动录像流程直接使用完整队列。需要另存当前粗定位点云的清理结果时，在粗定位成功后执行 `bash workflow.sh clean-cloud`。

仓库若通过解压源码快照安装，请在解压后将当前分支中单独提交的 `pruning/workflow_g38.sh`、`pruning/lab_small_plant.sh`、`pruning/local/g38/lab_plant.py`、`camera_schedule/multi_plant_mission.py`、`camera_schedule/visual_base_step_remote.py` 、`camera_schedule/autonomous_four_view.py` 和 `camera_schedule/robot_ops.sh` 放回同名位置。实验室录制使用 AGX SSD 已安装的权重、环境和标定。

大棚 V1 的人工逐组流程如下。V2 将第一条替换为 `bash workflow.sh greenhouse-six-view_v2`。两个终端的初始化与上文相同。

```bash
bash workflow.sh greenhouse-six-view
bash workflow.sh coarse --coarse-original  # 也可选 --coarse-fast
bash workflow.sh dual-plan
bash workflow.sh dual-status
GRASPGENX_SAMPLE_CHUNK=512 bash workflow.sh dual-run
# 实际完成剪切后登记，然后执行下一组
bash workflow.sh dual-next --manual-cut
GRASPGENX_SAMPLE_CHUNK=512 bash workflow.sh dual-run
```

整组跳过时用 `bash workflow.sh dual-next --skip-round` 替代手动剪切登记。手动选择近拍环境避障时，在当前 coarse 成功后执行 `bash workflow.sh clean-cloud`，建队后用 `bash workflow.sh dual-run-avoidance` 执行当前组。`GRASPGENX_SAMPLE_CHUNK=512` 只对该条命令及其子进程指定采样分块大小，省略时使用当前 AGX 配置。

实验室只检查刀口位姿时，在 `dual-plan` 后逐组执行 `bash workflow.sh dual-run`、`bash workflow.sh dual-status`，看完运行 `bash workflow.sh dual-next --inspect-only`。这会保留照片和位姿，登记本组未剪，推进一组。队列结束后执行 `travel-stow`。检查期间勿运行 `dual-auto-run` 或 `close both`。手动换株先确认收臂成功，再运行 `bash workflow.sh fixed-turn turn-left-90 FIXED_TURN_STANDALONE`。重复第二株的发现、接近、四视角和逐组检查。若两株检查后要重新拍摄，请先把机器人摆回第一株起点。解压旧快照时也请同步当前分支的 `camera_schedule/fixed_turn_remote.py` 和 `pruning/local/g38/dual_workflow.py`。
