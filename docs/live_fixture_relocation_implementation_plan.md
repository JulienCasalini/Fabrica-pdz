# Live fixture relocation: implementation plan (refined)

Refines `docs/live_fixture_relocation_plan.md` (the original design doc) after plan-mode
research grounded three repos (Fabrica-pdz, `~/Masterthesis-vision`,
`~/franka_ros2_ws/.../lbr_dual_arm_pdz_bringup`) and a Q&A round changed the scope of
Deliverables 3-6. Not yet implemented — this is the plan to build from when implementation
starts.

## Context

`docs/live_fixture_relocation_plan.md` is a design doc for making `plumbers_block_new_3`
work when the ArUco pickup fixture isn't at its assumed fixed pose: locate it live via
wrist cameras, scan it for a QA point cloud, and correct the plan's pickup poses before
running on the real KUKA rig.

During plan-mode research and Q&A, three things in the original doc's Deliverables 3-6
changed:

1. **New code that only needs ROS topics + a narrow control interface must not live
   inside Masterthesis-vision's own package.** User: *"make an own env and own folder
   instead of cramming everything into existing dirs... the scanning script could just
   copy the extrinsics from the Masterthesis-vision folder and subscribe to the
   information it needs via ROS so no reason to put it in the same folder and package as
   everything else."* So the ArUco-board solver, the tracker, the orbit/point-cloud scan
   script move into a **new standalone package**, not `Masterthesis-vision/src/...`.

2. **No offline replanning step, no `plan_selection.yaml` edit.** The original
   Deliverable 5/6 (`apply_fixture_pose_correction.py` → rewrite `pickup.json` → full
   `run_motion_plan_reliable.py` re-plan into a new log dir → add a yaml entry) is
   **scrapped**. User: *"Offline generated plans should not be changed. After the scan
   we just save the pointclouds and a file with the pose of the fixture in world frame.
   When the executor node is run the plan should be updated online, as we assume the
   transforms are not large deviations from the original."*

3. **The online correction is narrow, not a full re-plan.** Two alternatives were
   proposed — (a) rerunning the full collision-aware planner in-memory, or (b) a custom
   FK/IK-blend of the whole per-part transport path — and both were rejected. User: *"No
   as only the grasp poses change plan online an IK plan from the nominal pre-grasp pose
   to the real pre-grasp pose instead of the nominal grasp pose. Insert this piece in
   place of the nominal approach plan."* Grounded against `run_motion_plan.py`'s actual
   structure (read directly, see below), this means: only the two joint configs tied to
   grasping (`pickup_q_move`/`pickup_q_hold`, and the grasp-closing `arm_q`) depend on
   the fixture's absolute pose; the retract/transport/assembly path after the grasp
   closes is unaffected (it's relative to the grasped object, and its far end is the
   fixed assembly pose, not the fixture). So: recompute the two grasp-related joint
   targets via a **single fresh IK solve** against the corrected fixture pose (reusing
   the exact functions `run_motion_plan.py` already uses offline), replace the short
   approach segment leading into them with a **fresh straight-line IK path** (reusing
   `ArmMotionPlanner.plan_path_straight`, not RRT/STOMP), and splice that into a
   **loaded-but-unwritten copy** of the original `motion.pkl` — never touching the
   on-disk offline artifact.

This plan targets three repos, confirmed on disk during research:
- **Fabrica-pdz** (this repo, no ROS): frame math, nominal-pose export, the online
  grasp-correction patcher — all runnable/testable in the `fabrica-kuka-pdz8` conda env
  against the already-existing `logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/` data,
  with no hardware needed.
- **New standalone package** `~/fixture-relocation-scan/` (new directory, own venv):
  ArUco board pose solving, live tracking, orbit scan + point-cloud capture. Runs inside
  the existing `vision` Docker container (needs its ROS2/rclpy + RealSense stack) but is
  not part of Masterthesis-vision's own `src/` package. Needs a real ROS2/hardware
  session to build and test — not doable from an offline planning session.
- **lbr_dual_arm_pdz_bringup**: a new thin launch wrapper that runs the Fabrica-pdz
  patcher (in its conda env) before starting `plan_executor_node.py`, unchanged, on the
  patched scratch dir. Also needs the real ROS2 workspace + hardware to test end-to-end,
  but the wrapper itself is a small, low-risk shell script.

## Frame chain (verified numerically, not just read)

`lbr_dual_arm.xacro` (confirmed lines 100-124): `world`≡`base_link` (identity fixed
joint) → `lbr_one_link_0` (hold) at `(0,-0.42,0)`, `lbr_two_link_0` (move) at
`(0,0.42,0)`, both identity rotation. Matches `Masterthesis-vision/config/robot_bases.yaml`
(`robot_a`=origin=lbr_one=hold=left, `robot_b`=`(0,0.84,0)`=lbr_two=move=right).

The old formula lives in the **sibling** `~/Fabrica` repo (not Fabrica-pdz):
`planning/utils/generate_plumbers_block_gz_assets.py`:
```python
BOARD_MIDPOINT_CM = np.array([0.0, get_move_arm_pos('kuka')[1], 0.0])          # (0, 10, 0) cm
BOARD_TO_GAZEBO_ROT = Rotation.from_euler('z', 90, degrees=True)

def board_transform_matrix():
    R = BOARD_TO_GAZEBO_ROT.as_matrix()
    M = np.eye(4)
    M[:3, :3] = CM_TO_M * R
    M[:3, 3]  = -CM_TO_M * (R @ BOARD_MIDPOINT_CM)
    return M
```
Verified numerically against the xacro base positions: hold-arm board point
`(-42,10,2.5)` cm → `(0,-0.42,0.025)` m (matches xacro's `(0,-0.42,0)` except the known,
non-blocking Z riser-block discrepancy); move-arm board point `(42,10,2.5)` cm →
`(0,0.42,0.025)` m (matches `(0,0.42,0)`). This confirms the formula and gives an exact
worked assertion to encode.

`fixture/pickup.json` entries are `[x,y,z,rx,ry,rz]` (cm, intrinsic-xyz Euler radians),
written by `planning/run_fixture_gen.py`, in the **same board-native/workcell frame**
`board_transform_matrix()` operates on directly (not a separately-transformed frame) —
confirmed via `~/Fabrica`'s `pose_from_pickup()` applying the identical
`BOARD_MIDPOINT_CM`/rotation to raw pickup entries.

## Deliverables

### 1. Fabrica-pdz — `planning/utils/fixture_world_frame.py` (new)

Unchanged from the original design doc:
- `board_to_world_transform()` → 4x4 `T_world_board` (m), built from
  `get_hold_arm_pos('kuka')`/`get_move_arm_pos('kuka')` (`planning/robot/workcell.py`)
  the same way `board_transform_matrix()` did, with a runtime assertion that it maps
  those two points to `(0,∓0.42,·)` within tolerance (loud failure if `workcell.py` and
  the xacro ever drift again — this happened once already per `~/Fabrica`'s handoff
  doc).
- `board_to_arm_base_transform(role)` (`role ∈ {hold, move}`) → shift `T_world_board`'s
  translation by `+0.42`/`-0.42` m in y (derived, not hardcoded — verified above).
- `world_delta_to_board_delta(dx_m, dy_m, dyaw)` → rotate `(dx_m, dy_m)` by the inverse
  of `board_to_world_transform()`'s rotation, convert to cm; `dyaw` passes through
  unchanged (pure-Z rotation is frame-invariant). Needed by deliverable #5 below (this
  replaces what used to be inline in the scrapped `apply_fixture_pose_correction.py`).

### 2. Fabrica-pdz — `planning/tools/export_fixture_nominal_pose.py` (new CLI)

Unchanged from the original design doc: reads `fixture/markers.json` for a
`--log-dir`, applies both transforms to the board origin and every marker's
`T_fixture_marker_m`, writes `fixture/nominal_world_pose.json` (board origin + every
marker's pose in `world`/`lbr_one_link_0`/`lbr_two_link_0`, plus `opencv.*` fields
copied through unchanged). This is the only artifact the scan package reads from
Fabrica-pdz.

### 3. New standalone package — `~/fixture-relocation-scan/` (new top-level directory)

Own `requirements.txt` (numpy, scipy, opencv-python with `cv2.aruco.ArucoDetector` —
confirmed available as `opencv-python==4.13.0.92` in the `vision` container — open3d,
PyYAML) and own venv (`python3 -m venv --system-site-packages .venv`, layered on the
`vision` container's ROS2-sourced system Python so `rclpy` stays available while
cv2/open3d/scipy versions are pinned independently of Masterthesis-vision's
requirements files — needs a one-time check inside the container that this venv
composition actually works, flagged for hardware-side verification, not assumed).

Boundary with Masterthesis-vision, per explicit instruction — no imports of its `src/`
perception/calibration internals:
- **Camera/pose data**: subscribe directly via `rclpy` to the already-published topics
  (confirmed live: `rgb = /{cam_id}/camera/color/image_rect`,
  `info = /{cam_id}/camera/color/camera_info`, `flange_pose = /left/ee_pose` or
  `/right/ee_pose`, `cam_id ∈ {realsense_1, realsense_2}` for hold/move respectively).
  No dependency on Masterthesis-vision's `BoardPoseNode`/`multicam_grabber` code.
- **Extrinsics**: read `Masterthesis-vision/config/camera_extrinsics_realsense.yaml`
  directly by path (own small YAML loader, not an import) — single source of truth,
  avoids a stale vendored copy drifting. `realsense_1` (hold) ≈7.7cm from flange,
  `realsense_2` (move) ≈8.8cm — both roughly matching the doc's "≈9cm" figure.
- **Arm motion (park + orbit)**: the one deliberate exception — **import**
  `Masterthesis-vision/src/calibration/cartesian_impedance_dual_arm.py`'s
  `move_to_cartesian`/`move_to_joint_compliant` (+ `ArmTarget`/`JointTarget` dataclasses)
  directly. Reimplementing tuned, safety-relevant MoveIt-FK + impedance-controller
  motion control from scratch would duplicate real-robot-tested code for no benefit;
  this is a narrow, stable interface, not "everything else." Package runs in the same
  container/process space as Masterthesis-vision anyway (both need the sourced ROS2
  workspace), so the import is just a `sys.path` addition, not a new deployment
  dependency.
- **Fixture geometry**: read `fixture/nominal_world_pose.json` (deliverable #2's output)
  directly from the shared `~/Fabrica-pdz/logs/...` path — already how
  `plan_selection.yaml` references cross-repo paths today.

Files:
- `aruco_board_pose.py`: new from-scratch ArUco solver (Masterthesis-vision has **no**
  existing ArUco code — `handeye_flange_cam_realsense.py::_solve_board_pose` is a
  chessboard solver; mirror only its `(img_bgr, K) -> (T_cam_board, corners, reproj_err)`
  shape). Build a `cv2.aruco.Board` from `nominal_world_pose.json`'s
  `board_ids`/`board_obj_points_m`, `cv2.aruco.ArucoDetector` + `estimatePoseBoard`.
- `fixture_tracker.py`: `ArucoFixtureTracker` — subscribes RGB/CameraInfo/flange-pose
  (own rclpy subscriptions per above), composes
  `T_base_board = T_base_flange @ T_flange_cam @ T_cam_board`, holds last-known pose
  across dropouts, exposes `get_latest_pose()`.
- `look_at_pose.py`: builds a wrist Cartesian target whose camera axis points at a
  world target, honoring the ≈8cm flange→camera and 15.05cm flange→fingertip offsets so
  fingertip clearance (not camera clearance) is what's checked against the minimum
  standoff.
- `half_circle_waypoints.py`: orbit generator around the **live-corrected** board pose,
  near/far radii driven by the fingertip standoff, half-circle on the scanning arm's
  own side.
- `scan_fixture.py` (entry point, `--arm {hold,move}` or `--both`, `--report-only`):
  same 6-step behavior as the original design doc's Deliverable 4 §`scan_fixture.py`
  (park other arm at its plan's first joint waypoint from `motion.pkl`; point at
  nominal, lock on with widening search; average samples, orbit, backproject depth to
  points per waypoint; save `<arm>_pointcloud.ply` + `<arm>_board_pose.json`; `--both`
  combines into `fixture_pose_correction.json` — the SE(2) `(dx,dy,dyaw)` delta in world
  frame plus both cloud paths; `--report-only` stops after first lock-on as the frame-chain
  sanity check). **This is the only output the rest of the system consumes** — no
  pickup.json/motion.pkl writes happen here, matching "offline generated plans should
  not be changed."
- `<out>` defaults to `~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/`.

### 4. Fabrica-pdz — `planning/patch_motion_for_fixture_correction.py` (new, replaces old Deliverable 5)

Run in the `fabrica-kuka-pdz8` conda environment. The source log remains read-only and
the corrected plan is written to a new `--out-dir`.

1. Load the live world-frame `(dx, dy, dyaw)` from
   `fixture_pose_correction.json`, enforce the 15 cm / 30 degree bounds, and transform
   each pickup pose into the corrected fixture frame.
2. Load pickup boundaries from the generator-produced `motion_semantics.json`. Older
   `plumbers_block_new_3` logs use the checked-in, SHA-256-bound legacy manifest instead;
   a changed legacy `motion.pkl` is rejected rather than guessed from command labels.
3. At every pickup, solve a corrected grasp and an explicit hover pose exactly 5 cm
   above it in world +Z. Generate the descent as sequential IK samples along that
   corrected vertical Cartesian line. Generate the lift by reversing the descent, so
   it begins continuously at the corrected grasp.
4. Retarget the endpoint of the incoming free-space approach to the corrected hover and
   blend the outgoing lift back into the unchanged transport. The correction is thus
   complete before descent or gripper closure; it is not a late correction at grasp.
5. Fail closed on invalid metadata, transform bounds, IK failure, excessive IK branch
   drift, discontinuity, endpoint/FK mismatch, or the collision checks currently
   available to the patcher. Write both `motion.pkl` and `correction_report.json` to the
   scratch directory.

The generator now emits semantic pickup boundaries directly. This removes the need for
future plans to infer a hover from trajectory shape and preserves the boundary even when
an old plan's final approach happens to be diagonal.

### 5. lbr_dual_arm_pdz_bringup — `tools/run_corrected_plan.sh` (new wrapper, no executor code change)

A small shell wrapper keeps the ROS executor generic:
```bash
EXECUTOR=fri_cartesian_impedance_plan_executor_node \
  tools/run_corrected_plan.sh "$LOG_DIR" "$SCRATCH_DIR" --time-scale 2.5
```
The wrapper runs the patcher before any execution, then requires the report status to be
successful, the source hash to match, and every declared pickup to pass validation. Only
then does it invoke the executor with the scratch directory as its positional log path.
`config/plan_selection.yaml` is not changed.

## Verification

The implementation has unit coverage for semantic discovery/serialization, legacy-plan
hash binding, 5 cm hover construction, vertical descent/lift continuity, and runtime
failure cases. The serialized output can be checked with:

```bash
python -m planning.tools.validate_corrected_fixture_plan \
  --source-log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --corrected-dir "$SCRATCH_DIR"
```

The current five-pickup plan was patched using a measured correction and passed offline
FK validation: all hover heights were 5 cm, the descent/lift endpoints were continuous,
and all five report entries validated. The ROS wrapper also passed a dry run with a fake
executor.

Needs a real ROS2/hardware session (not doable from an offline planning session — write
to spec, static review only, call this out explicitly rather than claiming it works):
- Everything in `~/fixture-relocation-scan/` (ArUco detection, live tracking, arm
  parking/orbiting, point-cloud capture).
- `run_corrected_plan.sh` end-to-end against the real controllers.
- The original design doc's live verification steps (`--report-only` frame-chain
  sanity check, `--both` with a hand-nudged fixture, final on-hardware run) — still the
  right acceptance bar, just now to be run when hardware is available.

Full-scene dense collision validation, explicit singularity/manipulability thresholds,
and STOMP recovery remain intentionally open as Task 7. See
`docs/online_hover_correction_handoff_2026-09-07.md`.
