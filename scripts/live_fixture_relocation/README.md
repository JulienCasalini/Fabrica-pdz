# live_fixture_relocation — run scripts

## Quick start

Bring up the RealSense host, robot control, and MoveIt terminals first:

```bash
# A
cd ~/Masterthesis-vision && scripts/launch_host_realsense.sh

# B
ros2 launch lbr_dual_arm_bringup hardware.launch.py

# C
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py \
  mode:=hardware use_cartesian_impedance:=true
```

Then detect the left/hold and right/move fixture poses:

```bash
cd ~/Fabrica-pdz
scripts/live_fixture_relocation/01_left_hold_lockon.sh
scripts/live_fixture_relocation/02_right_move_lockon.sh
```

Each script now opens the dual grippers itself at start-up and shuts the gripper
node back down when it exits (success or failure) -- no manual terminal D step needed:

```bash
scripts/live_fixture_relocation/03_corrected_plan.sh --plan plumbers_block_new_3 --gripper --yield
```

`--plan NAME` selects the log directory under `logs/kuka_pdz8_cm_aruco/`.
`--gripper` is equivalent to `WITH_GRIPPER=1`; `--yield` passes `--yield` to the
FRI executor. The final step validates the corrected plan before the hardware gate
and delegates execution to the ROS `run_corrected_plan.sh` wrapper.

Three scripts that wrap the online fixture-correction loop from
`docs/live_fixture_relocation_quickstart.md` (flow of 2026-09-07: host-native,
start-of-session lock-on, least-motion-IK patcher). Run them **left → right → corrected**:

| # | script | what it does | motion | writes |
|---|--------|--------------|--------|--------|
| 1 | `01_left_hold_lockon.sh`  | open grippers → RealSense guard (`realsense_1`) → if publishing: plan viewpoints → keep the first 7 → stale-lead-in guard → JTC cycle → drive lock-on; if not, skip the scan → close grippers | yes (up to 7 vp), if camera present | `$FIX/hold_board_pose.json` (only if the camera was publishing) |
| 2 | `02_right_move_lockon.sh` | same for the `move` arm (lbr_two, right wrist cam, `realsense_2`) | yes (up to 7 vp), if camera present | `$FIX/move_board_pose.json` (only if the camera was publishing) |
| 3 | `03_corrected_plan.sh`    | open grippers → combine whichever of hold/move board poses exist (both → averaged as before; one → single-arm correction; neither → abort) → `fixture_pose_correction.json` **[gate]** → patch → report/hash + all five pickups → offline FK validation → hardware gate → ROS wrapper execution → close grippers | yes (full plan) | `$FIX/fixture_pose_correction.json`, `$SCRATCH/{motion.pkl,correction_report.json}`, `${SCRATCH}_execution/` |

`$FIX = ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/<PLAN>/fixture` (default `PLAN=plumbers_block_new_3`).

Each script opens `servo_gripper`'s dual grippers node at start-up and shuts it down on
exit (`trap frlr_gripper_stop EXIT`), regardless of whether the run succeeds, fails, or a
scan is skipped for a missing camera.

01/02 each check their wrist camera (`/realsense_1/.../color/image_rect` for hold,
`/realsense_2/.../color/image_rect` for move) for ~5s before scanning. If it isn't
publishing, that script skips its scan sequence instead of failing. Any existing active
pose for that arm is moved to `${arm}_board_pose_backup_<run-timestamp>.json`, so it
cannot be mistaken for the skipped scan. 03 then branches on which board-pose file(s)
exist: both → combined
(averaged) as before; exactly one → that arm's world-frame measurement is written directly
(flagged in the log); neither → 03
aborts.

## Rig bring-up first (host, one terminal each)

```
A  cd ~/Masterthesis-vision && scripts/launch_host_realsense.sh
B  ros2 launch lbr_dual_arm_bringup hardware.launch.py
C  ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=hardware use_cartesian_impedance:=true
```

1, 2, and 3 each need A B C. Each script sources conda `fabrica-kuka-pdz8` + ROS humble +
`~/franka_ros2_ws` itself, and now also launches its own `servo_gripper` dual-grippers
node at start-up (terminal D is no longer a manual step). `WITH_GRIPPER=1` / `--gripper`
on 03 still controls whether the FRI executor is *told* to command the grippers during
execution -- the gripper node itself runs for the whole script either way.

## Run

```bash
scripts/live_fixture_relocation/01_left_hold_lockon.sh --plan plumbers_block_new_3
scripts/live_fixture_relocation/02_right_move_lockon.sh --plan plumbers_block_new_3
scripts/live_fixture_relocation/03_corrected_plan.sh --plan plumbers_block_new_3 --gripper --yield
```

Every step is echoed and tee'd to `$FIX/relocation_runs/<script>_<ts>.log`; each script
ends with a `RESULT` block (lock-on: `T_base_board` + `reproj_err_px` + PASS/REVIEW/FAIL;
corrected: correction deltas, corrected hover/descent/grasp/lift paths, report/hash,
all five pickup validations, offline FK validation, executor exit code + flagged log lines).
Script 3 stops at the correction review gate and the final hardware review gate — type
`yes` to continue. The final motion path is delegated to the ROS
`run_corrected_plan.sh` wrapper, which patches and validates a fresh execution scratch
directory before invoking the executor.

## Options (environment variables)

| var | default | effect |
|-----|---------|--------|
| `PLAN` | `plumbers_block_new_3` | log dir under `logs/kuka_pdz8_cm_aruco/` |
| `--plan NAME` (01/02/03) | value of `PLAN` | command-line form of plan selection |
| `JTC_TIME_SCALE` | `4` | `scan_fixture --jtc-time-scale` (idle-arm-park safety) |
| `SEAM_TOL_DEG` | `1.0` | stale-lead-in guard threshold |
| `ASSUME_YES` | `0` | `1` = auto-approve every review gate (non-interactive) |
| `FORCE_NOMINAL` | `0` | `1` = re-export `nominal_world_pose.json` even if present |
| `ZERO_YAW` (03) | `0` | `1` = zero `dyaw_rad` after combine, keep `dx/dy`, preserve `dyaw_rad_computed` + backup |
| `SCRATCH` (03) | `/tmp/<PLAN>_corrected_<ts>` | patched-plan dir (must not pre-exist) |
| `EXEC_SCRATCH` (03) | `${SCRATCH}_execution` | fresh wrapper execution dir (must not pre-exist) |
| `ASSEMBLY_DIR` (03) | `assets/fabrica/plumbers_block` | patcher `--assembly-dir` |
| `EXEC_TIME_SCALE` (03) | `1` | executor `--time-scale` (raise to slow a first pass) |
| `WITH_GRIPPER` (03) | `0` | `1` = executor `--gripper` (needs terminal D) |
| `RESEED_START` (03) | `1` | re-seed the first arm move onto the measured pose + a ~2.5 s ramp before the executor's bridge; `0` disables |
| `RESEED_RAMP_SECONDS` (03) | `2.5` | ramp duration for `RESEED_START` |
| `--gripper` (03) | off | equivalent to `WITH_GRIPPER=1` |
| `--yield` (03) | off | pass `--yield` to `fri_cartesian_impedance_plan_executor_node` |
| `ROS_RUN_CORRECTED_PLAN` (03) | `~/franka_ros2_ws/src/.../tools/run_corrected_plan.sh` | authoritative patch/verify/execute wrapper |

The ROS wrapper is the authoritative execution path. It requires both `motion.pkl` and
`correction_report.json`, verifies the validated status, corrected-plan hash, and pickup
records, then invokes ROS only after those checks pass.

### Corrected-lift trajectory conditioning

The shared correction patcher used by both this hardware flow and `04_mujoco_corrected_plan.sh`
defaults to a dense, exact-self-collision-checked joint-space reconnect once a part has cleared
the fixture. It falls back to Cartesian/RRT-STOMP only when that direct reconnect is invalid.
The hardware gate prints the `fixture_exit_reconnect` mode for every reused nominal lift tail.

The corrected local retreat now uses the nominal pickup-retract logic: regularized IK at 5 mm
vertical knots, followed by joint interpolation to the 1 mm execution cadence. The reverse path
is the descent, so it shares exactly the same grasp/hover joint endpoints as the post-close lift.
Every IK knot is hard-gated at a 2 deg maximum single-joint change and a 0.02 minimum scaled
Jacobian inverse condition (`sigma_min / sigma_max`); a rejected knot fails closed and requires a
different reviewed pickup branch or retreat plan.

This resolves the recorded `plumbers_block_new_3` part-4 artifact before fixture exit: the former
first-lift A5 change of 0.0706 rad (4.04 deg) is `-0.000126 rad` (`-0.0072 deg`) in the verified
corrected plan, whose largest local-lift execution step is 0.001455 rad (0.0834 deg). The shared
patcher is used by both this real FRI flow and `04_mujoco_corrected_plan.sh`.

## Offline MuJoCo phase-3 simulation

`04_mujoco_corrected_plan.sh` does not depend on scripts 01–03 or any live rig process. It
generates a simulated world-frame board pose, runs the production phase-3 correction patcher
into a fresh `/tmp` output directory, and plays the resulting corrected plan in MuJoCo. Add
`--viewer --realtime` for visual playback. Full instructions:
[`live_fixture_relocation_MUJOCO_QUICKSTART.md`](../../docs/live_fixture_relocation_MUJOCO_QUICKSTART.md).
