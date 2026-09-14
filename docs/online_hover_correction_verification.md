# Online hover correction verification

The corrected plan must be generated after the ArUco scan and before starting the executor.
The patcher creates `motion.pkl` and `correction_report.json` in a fresh scratch directory.

## Offline checks

```bash
conda run -n fabrica-kuka-pdz8 python -m planning.patch_motion_for_fixture_correction \
  --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --assembly-dir assets/fabrica/plumbers_block \
  --correction logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/fixture_pose_correction.json \
  --out-dir /tmp/plumbers_hover_corrected

conda run -n fabrica-kuka-pdz8 python -m planning.tools.validate_corrected_fixture_plan \
  --corrected-dir /tmp/plumbers_hover_corrected \
  --source-log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3
```

The validator checks all five pickups for an exact joint-space join, a 5 cm hover, fixed XY
and orientation, monotonic descent/lift, and a matching corrected-plan hash.

## Mock execution

Start the normal mock bringup and run `run_corrected_plan.sh` without a gripper backend. Confirm
that each arm completes lateral/yaw alignment at hover, descends vertically, and lifts
vertically. The launcher must print `validated corrected plan` before invoking ROS.

## Supervised hardware check

1. Use a small measured fixture offset and review `fixture_pose_correction.json`.
2. Patch into a new scratch directory and run the offline validator.
3. First execute arm-only at a slow time scale with an operator at the stop.
4. Confirm every lateral/yaw correction finishes 5 cm above the part.
5. Enable grippers only after the arm-only run passes; retain the correction report and log.

Manipulability thresholds, full-scene dense-edge checking, and STOMP recovery remain Task 7.
