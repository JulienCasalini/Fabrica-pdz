# Quickstart: live fixture relocation

For the current corrected-pickup MoveIt/RViz accept/reject workflow, including mock bringup,
live bringup, and safety-relevant flags, see
[`live_fixture_relocation_ik_review_quickstart.md`](live_fixture_relocation_ik_review_quickstart.md).

> **Scan-viewpoint planner retuned 2026-09-10.** Behaviour changed in ways you will notice
> at the terminal — read this before your first run after the change:
>
> - **CHOMP now plans every segment** (the straight-line fast path is gone), 1.0 s x 3
>   attempts each, and prints a `===== CHOMP ACTIVE =====` banner per segment. Step (1)
>   below takes noticeably longer than it used to. `segment tiers` is now all `chomp`.
> - **Viewpoint 0 is the viewpoint nearest the arm's current joints**, pinned there. The
>   lock-on flow drives the first seven planned viewpoints by default.
> - **All planner tuning now lives in one file**,
>   `~/fixture-relocation-scan/config/viewpoint_planner.yaml` — sampling density, the
>   workspace gates, score weights, IK seed count, the orientation objective, and the
>   trajectory reselect budget. Edit it and re-run; no code change, no reinstall.
>   (`FIXTURE_SCAN_PLANNER_YAML` points elsewhere.)
> - **If planning fails or the scan comes out sparse, raise
>   `workspace_filter.max_tcp_base_dist_m` first** (currently `0.65`). It is by far the
>   most sensitive knob: at `0.60` the survivor pool roughly halves.
>
> Check a retune offline in ~4 s, no robot and no ROS:
> `cd ~/fixture-relocation-scan && python3 tools/funnel_smoke.py`

## Run this first

Bring up the RealSense host, robot control, and MoveIt terminals:

```bash
# Terminal A
cd ~/Masterthesis-vision && scripts/launch_host_realsense.sh

# Terminal B
ros2 launch lbr_dual_arm_bringup hardware.launch.py

# Terminal C
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py \
  mode:=hardware use_cartesian_impedance:=true
```

From another terminal, detect both fixture poses:

```bash
cd ~/Fabrica-pdz
scripts/live_fixture_relocation/01_left_hold_lockon.sh --plan plumbers_block_new_3
scripts/live_fixture_relocation/02_right_move_lockon.sh --plan plumbers_block_new_3
```

For a real grasp, start the grippers in Terminal D:

```bash
source ~/gripper/ros2/servo_gripper/setup_gripper_env.sh
ros2 launch servo_gripper dual_grippers.launch.py
```

Then run the complete corrected-plan flow:

```bash
scripts/live_fixture_relocation/03_corrected_plan.sh --plan plumbers_block_new_3 --gripper --yield
```

`--plan NAME` selects the plan directory under
`~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/`. `--gripper` is equivalent to
`WITH_GRIPPER=1`. `--yield` passes `--yield` to
`fri_cartesian_impedance_plan_executor_node`. The script pauses for correction and
hardware review gates before final execution.

Correct a KUKA/PDZ plan online when the printed ArUco pickup fixture isn't exactly where the
offline plan assumed — locate it live via the wrist cameras, patch just the grasp-tied joint
targets, and run the (unchanged) executor against the patched copy.

Full design: [`live_fixture_relocation_implementation_plan.md`](live_fixture_relocation_implementation_plan.md).
Architecture: [`live_fixture_relocation_handoff.md`](live_fixture_relocation_handoff.md).
Guided, gated hardware run: [`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md).
Latest session: [`live_fixture_relocation_session_2026-09-07_handoff.md`](live_fixture_relocation_session_2026-09-07_handoff.md).

For an offline MuJoCo run that samples a simulated board pose, skips live lock-on, and immediately patches/runs the phase-3 corrected plan, see [`live_fixture_relocation_MUJOCO_QUICKSTART.md`](live_fixture_relocation_MUJOCO_QUICKSTART.md).

**Everything runs on the HOST now** (not the `vision` container — the scan's motion layer
imports `lbr_dual_arm_pdz_bringup`). Worked here for **`plumbers_block_new_3`**
(`~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3`).

`$LOG` = `~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3`,
`$FIX` = `$LOG/fixture` in the commands below.

---

## 0. Environments

```bash
# conda env with Fabrica-pdz planning + the scan package deps
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
# ROS 2 + the dual-arm bringup/executor workspace
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

The scan CLIs (`fixture_scan.run_viewpoint_planner`, `fixture_relocation_scan.scan_fixture`)
need **all three** sourced at once (conda env + ROS + franka_ros2_ws). Run from
`~/fixture-relocation-scan`.

---

## 1. Bring up the rig (four terminals, host)

| # | Terminal | Command |
|---|---|---|
| A | RealSense driver + rectification | `cd ~/Masterthesis-vision && scripts/launch_host_realsense.sh` (tmux `mv_host_realsense`; add `--no-visualize --no-foxglove` for a lean run). Want `color/image_rect` + `aligned_depth_to_color/image_rect` ≥ ~25 Hz on **both** wrist cams. |

> **If Terminal B's right-arm controller drops `COMMANDING_ACTIVE` mid-bringup**
> (`ros2_control_node` logs `LBR left COMMANDING_ACTIVE. Please re-run lbr_bringup`) while
> Terminal A is up, this pipeline never actually needs the ZED2i (the fixture-scan flow below
> only uses the two wrist RealSense cams), so use it to isolate/avoid the cause:
> - Confirm the host's cpufreq governor is `performance`, not `powersave`
>   (`sudo cpupower frequency-set -g performance` — doesn't persist across reboot, but cheap
>   and correct to do regardless).
> - `scripts/launch_host_realsense.sh --realsense-only` drops the ZED2i entirely. **This alone
>   was NOT sufficient** in the 2026-09-14 session — the drop still happened with no ZED2i in
>   the stack.
> - Current suspect: `realsense_2` (bolted to the RIGHT arm — the one whose controller drops)
>   was observed repeatedly losing its USB connection and retrying `open()`; a real USB
>   reset/re-enumeration is a much more direct disruptor of the same-host FRI real-time thread
>   than a driver-level retry loop. `--rs1-only` / `--rs2-only` bring up just one wrist camera
>   to isolate which one (if either) is the trigger — not yet confirmed. If it's
>   `realsense_2`, check the physical USB cable/connector at the right wrist before suspecting
>   software. See
>   [`Masterthesis-vision/docs/realsense_pipeline_cli.md`](../../Masterthesis-vision/docs/realsense_pipeline_cli.md#2-scriptslaunch_host_realsensesh)
>   for the up-to-date debugging trail.
| B | Robot control | `ros2 launch lbr_dual_arm_bringup hardware.launch.py` — FRI + combined 14-joint `joint_trajectory_controller` under `/lbr_dual_arm`. Each arm's smartPad set to `CARTESIAN_IMPEDANCE_CONTROL` / `POSITION` / 10 ms. |
| C | Namespaced MoveIt | `ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=hardware use_cartesian_impedance:=true` — serves `/lbr_dual_arm/{compute_ik,compute_fk,check_state_validity,apply_planning_scene,move_action}`. |
| D | Servo grippers (only for a real-grasp run) | `source ~/gripper/ros2/servo_gripper/setup_gripper_env.sh` then `ros2 launch servo_gripper dual_grippers.launch.py`. Homes both sides; gives `/left` + `/right` `gripper_controller/{open,close,calibrate}`. |

Read-only checks: controllers `active`; `/lbr_dual_arm/joint_states` publishing; the four
`/realsense_{1,2}/camera/color/{image_rect,camera_info}` topics live.

---

## 2. (One-time) recalibrate the wrist hand-eye extrinsics

Only when a fresh `tools/recalibrate_cam_flange.py` run has produced a new
`~/fixture-relocation-scan/tools/camera_transforms_recalibrated.yaml`. Copy its `left` /
`right` blocks into the two files the pipeline reads, keeping a timestamped backup, and change
**contents only, not paths** — the pipeline's default extrinsics path is
`~/Masterthesis-vision/config/camera_extrinsics_realsense.yaml`:

```bash
TS=$(date +%Y%m%dT%H%M%S)
cp ~/Masterthesis-vision/config/camera_extrinsics_realsense.yaml{,.bak_$TS}
cp ~/fixture-relocation-scan/tools/camera_transforms.yaml{,.bak_$TS}
# then edit realsense_1 (<- left) and realsense_2 (<- right) R/t in
#   ~/Masterthesis-vision/config/camera_extrinsics_realsense.yaml
# and left/right R/t in
#   ~/fixture-relocation-scan/tools/camera_transforms.yaml
# leave realsense_nominal / zed2i_1 / realsense_2_initial_guess_cad untouched.
```

## 3. Export the fixture's nominal pose (once per fixture generation)

```bash
cd ~/Fabrica-pdz
python -m planning.tools.export_fixture_nominal_pose --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3
# -> $FIX/nominal_world_pose.json
```

## 4. Locate the fixture live

Two options. **Full scan** (`--plan-viewpoints`, orbit of ~8 viewpoints per arm, also feeds
the diagnostic point cloud) or, when the fixture is screwed down and roughly nominal, the
**start-of-session lock-on** (the first seven planned viewpoints per arm, no depth capture).

### 4a. Start-of-session lock-on (per arm: `hold` then `move`)

```bash
cd ~/fixture-relocation-scan
FIX=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture
MOTION=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/motion.pkl

# (1) plan the viewpoints from the arm's live pose -- NO MOTION
python3 -m fixture_scan.run_viewpoint_planner --arm hold \
  --nominal-pose $FIX/nominal_world_pose.json --motion-pkl $MOTION \
  --out $FIX/scan_program_hold.json
#   check, in the printed summary:
#     scored survivors   >= ~80 per arm  (n_samples 500, max_tcp_base_dist 0.65)
#     IK-feasible        >= 8            <- if lower, raise max_tcp_base_dist_m in
#                                           config/viewpoint_planner.yaml and re-run
#     reserve (fallbacks) > 0            <- the pool CHOMP pulls replacements from
#     segment tiers      all "chomp"
#     "planned TCP z ... FK ... z ..."   match to a few mm
#   expect a "===== CHOMP ACTIVE =====" banner per segment; this step is slow now.

# (2) retain the first seven viewpoints -- NO MOTION
python3 - <<'PY'
import json, numpy as np
FIX="/home/pdzuser/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture"
p=json.load(open(f"{FIX}/scan_program_hold.json")); p["viewpoints"]=p["viewpoints"][:7]
p["meta"]["n_viewpoints"]=len(p["viewpoints"]); p["meta"]["segment_tiers"]=p["meta"].get("segment_tiers",[])[:len(p["viewpoints"])]
json.dump(p,open(f"{FIX}/scan_program_hold_lockon.json","w"),indent=2)
print("traj[0] (deg):", np.round(np.degrees(np.array(p["viewpoints"][0]["trajectory"][0])),2).tolist())
PY
#   verify traj[0] == live lbr_one joints to < 1 deg (stale-lead-in guard)

# (3) cycle the JTC so state.desired == actual on BOTH arms, then drive the lock-on -- MOTION
ros2 control set_controller_state joint_trajectory_controller inactive -c /lbr_dual_arm/controller_manager
ros2 control set_controller_state joint_trajectory_controller active   -c /lbr_dual_arm/controller_manager
python3 -m fixture_relocation_scan.scan_fixture --arm hold \
  --scan-program $FIX/scan_program_hold_lockon.json \
  --nominal-pose $FIX/nominal_world_pose.json --motion-pkl $MOTION \
  --out-dir $FIX --no-capture-depth --jtc-time-scale 4
#   -> $FIX/hold_board_pose.json  (read back T_base_board t + reproj_err_px; expect < ~1 px)

# repeat (1)-(3) with --arm move  (--out $FIX/scan_program_move.json,
#   scan_program_move_lockon.json, verify vs live lbr_two)  -> $FIX/move_board_pose.json
```

`--jtc-time-scale 4` is required — the default is too fast for the FRI cartesian-impedance
path monitor and trips a cabinet protective stop on the idle-arm park. Cycle the JTC before
**each** arm (the previous arm's motion + impedance droop leaves the seam stale).

### 4b. Full scan (alternative)

```bash
cd ~/fixture-relocation-scan
python3 -m fixture_relocation_scan.scan_fixture --arm hold --plan-viewpoints \
  --nominal-pose $FIX/nominal_world_pose.json --motion-pkl $MOTION \
  --out-dir $FIX --capture-depth --dwell-s 0.75 --jtc-time-scale 4
# then --arm move ; board poses land in $FIX as above.
```

## 5. Combine the board poses → `fixture_pose_correction.json` (no motion)

Do **not** use `scan_fixture --both` (it re-scans). Combine the two existing poses directly:

```bash
cd ~/fixture-relocation-scan
FIX=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture
python3 - <<'PY'
import json, numpy as np, os
from fixture_relocation_scan.scan_fixture import combine_into_correction
FIX=os.environ.get("FIX") or "/home/pdzuser/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture"
res=lambda a:{"T_base_board":np.array(json.load(open(f"{FIX}/{a}_board_pose.json"))["T_base_board"],float),
             "reproj_err_px":json.load(open(f"{FIX}/{a}_board_pose.json"))["reproj_err_px"],
             "pose_path":f"{FIX}/{a}_board_pose.json","cloud_path":f"{FIX}/{a}_pointcloud.ply"}
out=combine_into_correction(res("hold"),res("move"),f"{FIX}/nominal_world_pose.json",FIX)
c=json.load(open(out)); print(out)
print(f"dx={c['dx_m']*1000:+.2f} mm  dy={c['dy_m']*1000:+.2f} mm  dyaw={np.degrees(c['dyaw_rad']):+.3f} deg")
PY
```

**STOP and review.** Per-arm `dx/dy` should agree to a few mm and `dyaw` to < ~0.5°. If a
single-viewpoint lock-on gives a noisy `dyaw` (arms disagree > ~1°, low camera frame rate),
consider zeroing it: keep `dx_m/dy_m`, set `dyaw_rad = 0` (leave `dyaw_rad_computed` as a
record). All values must be < 15 cm planar / 30° yaw or the patcher refuses.

## 6. Patch the plan (no motion)

```bash
cd ~/Fabrica-pdz
SCRATCH=/tmp/plumbers_block_new_3_corrected_$(date +%Y%m%d_%H%M%S)   # must not pre-exist
python -m planning.patch_motion_for_fixture_correction \
  --log-dir  logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --assembly-dir assets/fabrica/plumbers_block \
  --correction logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/fixture_pose_correction.json \
  --out-dir "$SCRATCH"
```

Prints one `[patch] <arm> pickup part N: least-motion IK <deg> from nominal, k/10 seeds
FK-valid` line per grasp-tied target. For a mm-scale correction each drift should be a few
degrees. The patcher **fails closed** on: correction > 15 cm / 30°; any IK/collision failure;
or a least-motion target exceeds the 300° combined seven-joint L2 guard. It reads generator
semantics (or the hash-bound legacy manifest for this plan), corrects an explicit hover exactly 5 cm above
each grasp, regenerates the complete vertical descent and reverse lift in the corrected
frame, and blends the neighboring free-space segments. It writes both `motion.pkl` and
`correction_report.json`; review all five pickup records before motion.

Validate the serialized result before execution:

```bash
python -m planning.tools.validate_corrected_fixture_plan \
  --source-log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --corrected-dir "$SCRATCH"
```

## 7. Play the corrected plan (MOTION)

Terminals A–C up (D too for a real grasp). At each pickup, verify that fixture alignment
finishes at the hover, before the vertical descent and gripper close.

```bash
source ~/gripper/ros2/servo_gripper/setup_gripper_env.sh   # only if --gripper
source ~/franka_ros2_ws/install/setup.bash
ros2 run lbr_dual_arm_pdz_bringup fri_cartesian_impedance_plan_executor_node \
  "$SCRATCH" --time-scale 2.5 [--gripper]
```

- `fri_cartesian_impedance_plan_executor_node` = the executor for this rig (cabinet-side FRI
  Cartesian impedance; combined 14-joint JTC; tolerates `GOAL_TOLERANCE_VIOLATED` every segment).
- `--time-scale 2.5` — gentle first pass; raise later. Confirm the banner says
  `log_dir = $SCRATCH` before anything moves.
- `--gripper` (= `--gripper-backend servo`) needs terminal D up and the executor's own shell
  sourced with `setup_gripper_env.sh`. Without it the grippers are skipped (arm-only —
  validates approach geometry without grasping).
- The lift now starts from the corrected grasp and the outgoing path is blended back to
  ordinary transport, eliminating the former discontinuity at grasp/lift.
- Open Task 7: the present checks do not yet provide dense full-scene collision validation,
  explicit manipulability/singularity thresholds, or STOMP recovery. Use an arm-only,
  reduced-speed trial before enabling the grippers.

Preferred one-shot patch+verify+run wrapper (re-runs step 6 and refuses execution if the
report, source hash, or any pickup validation fails):
`EXECUTOR=fri_cartesian_impedance_plan_executor_node
~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh
$LOG $SCRATCH --time-scale 2.5 --gripper`.

---

## Order of operations, condensed

```
1.  scripts/launch_host_realsense.sh                                   # term A
2.  ros2 launch lbr_dual_arm_bringup hardware.launch.py                # term B
3.  ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=hardware use_cartesian_impedance:=true   # term C
4.  setup_gripper_env.sh ; ros2 launch servo_gripper dual_grippers.launch.py   # term D (real grasp only)
5.  python -m planning.tools.export_fixture_nominal_pose --log-dir $LOG          # once per fixture
6.  run_viewpoint_planner --arm hold  -> retain first 7 viewpoints -> cycle JTC -> scan_fixture --arm hold  --scan-program ..._lockon.json --no-capture-depth --jtc-time-scale 4
7.  run_viewpoint_planner --arm move  -> retain first 7 viewpoints -> cycle JTC -> scan_fixture --arm move  --scan-program ..._lockon.json --no-capture-depth --jtc-time-scale 4
8.  combine_into_correction(hold, move)  ->  $FIX/fixture_pose_correction.json     # STOP: review dx/dy/dyaw
9.  python -m planning.patch_motion_for_fixture_correction --correction ... --out-dir $SCRATCH   # STOP: review five report entries
10. python -m planning.tools.validate_corrected_fixture_plan --source-log-dir $LOG --corrected-dir $SCRATCH
11. tools/run_corrected_plan.sh $LOG <new-scratch-dir> --time-scale 2.5 [--gripper]  # preferred one-shot path
```

---

## Offline self-checks (no hardware, no docker)

```bash
cd ~/Fabrica-pdz && conda activate fabrica-kuka-pdz8
python planning/tests/test_fixture_world_frame.py
python -m pytest planning/tests/test_fixture_correction_paths.py \
  planning/tests/test_motion_semantics.py \
  planning/tests/test_legacy_fixture_boundaries.py
python -m unittest planning.tests.test_fixture_correction_runtime

cd ~/fixture-relocation-scan
# full Phase-1 funnel with a realistic reference camera orientation (pinocchio FK from
# the arm's first motion.pkl waypoint) -- the check to run after any YAML retune:
python3 tools/funnel_smoke.py
python3 tools/funnel_smoke.py --max-base-dist 0.60 0.65 0.70   # sensitivity sweep
# cheaper, but R_ref=None so the orientation objective is a no-op:
python3 -m fixture_scan.run_viewpoint_planner --arm hold --geometry-only
python3 -m fixture_scan.run_viewpoint_planner --arm move --geometry-only
for t in tests/test_fixture_scan_*.py tests/test_depth_decode.py \
         tests/test_scan_cloud_backproject.py tests/test_build_scan_cloud_smoke.py; do python3 "$t" | tail -1; done
```
