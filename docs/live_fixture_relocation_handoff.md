# Handoff — live fixture relocation

**Date:** 2026-09-05
**Scope:** all 5 deliverables of the live fixture relocation feature — locating a misplaced
ArUco pickup fixture live via wrist cameras and correcting the plan online, without touching
any offline-generated artifact.

Companion docs: [`live_fixture_relocation_implementation_plan.md`](live_fixture_relocation_implementation_plan.md)
(the design, with every decision's rationale), [`live_fixture_relocation_quickstart.md`](live_fixture_relocation_quickstart.md)
(exact commands), [`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md)
(guided first hardware run).

---

## 1. The problem, in one paragraph

`plumbers_block_new_3`'s plan (`motion.pkl`) is planned offline assuming the ArUco pickup
fixture sits exactly where `planning/robot/workcell.py` says it does. If the real, printed
fixture is off by a few cm/degrees (bumped, re-clamped, printed fixture tolerance), the plan's
pickup approach and grasp targets are wrong by the same amount, even though every other part of
the plan is unaffected (only the fixture-relative geometry moved). This feature locates the real
fixture live and corrects **only** those two grasp-tied targets per part, online, at
launch time — never re-planning, never touching the offline artifacts.

## 2. The three repos and what each one owns

```
Fabrica-pdz (this repo, no ROS)          fixture-relocation-scan (new, ROS2)      lbr_dual_arm_pdz_bringup (ROS2, in ~/franka_ros2_ws)
─────────────────────────────            ──────────────────────────────           ────────────────────────────────────────────────
frame math (board <-> world/arm-base)    ArUco board pose solver                  tools/run_corrected_plan.sh
nominal-pose export (offline, once)      live tracker (rclpy)                       -> shells to the Fabrica-pdz patcher
online grasp-target patcher              orbit-scan + point cloud                  -> then ros2 run plan_executor_node
                                          fixture_pose_correction.json writer          (or hardware_plan_executor_node), unchanged
```

Data flows **left to right, once per session**: Fabrica-pdz exports the fixture's nominal pose
→ fixture-relocation-scan locates it for real and writes one JSON → Fabrica-pdz's patcher
consumes that JSON and produces a patched `motion.pkl` copy → `lbr_dual_arm_pdz_bringup` runs
the unmodified executor against that copy. Nothing flows back; nothing offline is ever
rewritten.

## 3. File-by-file map (where to look for a change)

### Fabrica-pdz

| File | Role |
|---|---|
| `planning/utils/fixture_world_frame.py` | The one source of truth for board-native cm frame ↔ `world` / `lbr_one_link_0` / `lbr_two_link_0`, re-derived from `planning/robot/workcell.py`'s arm-base positions (not hardcoded) with a runtime assertion against drift. `world_delta_to_board_delta()` is what converts the scan's world-frame correction into the frame `pickup.json` lives in. |
| `planning/tools/export_fixture_nominal_pose.py` | One-shot CLI: `fixture/markers.json` → `fixture/nominal_world_pose.json` (board origin + every marker's pose in all three frames, plus the `opencv.*` block copied through). The *only* Fabrica-pdz artifact `fixture-relocation-scan` reads. |
| `planning/patch_motion_for_fixture_correction.py` | The online patcher. Reads `fixture_pose_correction.json` + the log dir's `precedence.pkl`/`grasps.pkl`/`tree*.pkl`/`fixture/pickup.json`/`motion.pkl` **read-only**, recomputes just `pickup_q_hold` (once) and `pickup_q_move` (once per assembly step) via `run_motion_plan.get_pickup_arm_q`, replans just the short approach into each via `ArmMotionPlanner.plan_path_straight` from the parked pose already recorded in `motion.pkl`, and writes a patched `motion.pkl` into a fresh `--out-dir`. Aborts before touching anything if the correction exceeds `MAX_TRANSLATION_M`/`MAX_YAW_RAD` (15 cm / 30°); aborts (raises) on any IK/path failure. **This is where almost all future logic changes belong** — it's the only place that reasons about which joint targets are fixture-dependent. |
| `planning/tests/test_fixture_world_frame.py` | Self-contained frame-math checks (no hardware). |

### `~/fixture-relocation-scan` (new repo, plain directory, no ROS package manifest — a
plain Python package run with `python3 -m fixture_relocation_scan.scan_fixture`)

| File | Role |
|---|---|
| `fixture_relocation_scan/aruco_board_pose.py` | Pure `cv2`/numpy, **no rclpy**. `load_board_from_nominal_pose()` builds a `cv2.aruco.Board` from `nominal_world_pose.json`'s `opencv.*` block; `solve_board_pose(img_bgr, K, board, dictionary)` → `(T_cam_board, corners_px, reproj_err_px)`, raises on failure. Independently testable — see `tests/test_aruco_board_pose_synthetic.py`. |
| `fixture_relocation_scan/fixture_tracker.py` | `ArucoFixtureTracker(Node)` — subscribes RGB/CameraInfo/flange-pose for one wrist camera (`realsense_1`=hold=`/left/ee_pose`, `realsense_2`=move=`/right/ee_pose`), decodes messages without `cv_bridge`, loads `T_flange_cam` directly from `Masterthesis-vision/config/camera_extrinsics_realsense.yaml` (own tiny loader), composes `T_base_board`, holds last-known pose across dropouts. |
| `fixture_relocation_scan/look_at_pose.py` | Pure math. `solve_look_at_flange_pose()` solves a flange pose whose camera axis points at a target with a given **fingertip** (not camera) standoff — see §5's open geometric assumption. `flange_matrix_to_arm_target()` wraps that into Masterthesis-vision's `ArmTarget`. |
| `fixture_relocation_scan/half_circle_waypoints.py` | Pure math. Orbit viewpoints on the scanning arm's own side of the table only (hold=-Y, move=+Y, matching `Masterthesis-vision/config/robot_bases.yaml`). |
| `fixture_relocation_scan/scan_fixture.py` | Entry point, 6-step scan (park other arm → point at nominal → lock-on → average+orbit → save cloud+pose → `--both` combines into `fixture_pose_correction.json`). **The only file in this whole feature that can move a real robot** — it's the only importer of `CartesianImpedanceDualArmClient`. |
| `tests/` | `test_aruco_board_pose_synthetic.py` (renders a known synthetic ArUco scene, checks pose recovery — no hardware needed at all), `test_half_circle_waypoints.py`, `test_look_at_pose.py` (both pure math). |

### `lbr_dual_arm_pdz_bringup` (`~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup` — itself a nested git submodule, `LucasG2001/lbr_dual_arm_pdz`, branch `main`)

| File | Role |
|---|---|
| `tools/run_corrected_plan.sh` | The only new file. Shells to the Fabrica-pdz patcher (`conda run -n fabrica-kuka-pdz8`), then `ros2 run lbr_dual_arm_pdz_bringup $EXECUTOR SCRATCH_DIR ...` ($EXECUTOR defaults to `plan_executor_node`; override to `hardware_plan_executor_node` for real FRI). `config/plan_selection.yaml` and `plan_executor_node.py` are **completely unchanged** — the positional `log_dir` argument (which already existed, and already wins over `--plan`/the config file) is all this feature needed. |

## 4. Why the patcher only ever touches two joint targets

Traced directly from `planning/run_motion_plan.py`: the **only** two call sites that use
`part_pickup_pose` (the thing that changes if the fixture moves) are `get_pickup_arm_q` for the
hold arm's single pickup (`step == 0` only — one part is held through the whole assembly) and
for the move arm's pickup at every step (one part per step). Nothing else in the whole
plan-building loop reads `part_pickup_pose`. So exactly `1 + len(sequence)` joint targets are
ever fixture-dependent, and the patcher's job reduces to: find those targets in the already-built
`motion.pkl`, resolve them again against the corrected pickup pose, and replace the short
approach path that ends at each one.

**Locating them in `motion.pkl` without re-running the RNG-sensitive planning loop:** the hold
arm's pickup is the *first* `('hold','arm',...,active_part=None,'transport')` entry (the other
one — final home return — comes much later). The move arm's pickup-per-step is the *last*
`('move','arm',...,active_part=None,'switch')` entry in each run of consecutive such entries
before that step's `('move','gripper',...,'close')` — a "switch" splits into two path entries
around a gripper-open command when the pickup needs a different aperture than whatever the
gripper was already at; only the second (or the only) one ends at the fixture-dependent target.
This is pure tag-scanning over the *already-computed* `motion.pkl`, no replanning or RNG-state
reproduction needed — see the module docstring in `patch_motion_for_fixture_correction.py` for
the full reasoning.

## 5. Known gaps / things a future session should check

- **`look_at_pose.py`'s geometric assumption is unverified against the real gripper CAD.** It
  assumes the fingertip sits purely along the flange's local +Z (tool) axis,
  `FLANGE_TO_FINGERTIP_M = 0.1505` m ahead of the flange (a figure the user gave directly,
  recorded in `docs/live_fixture_relocation_plan.md`, not derived from any repo file). If the
  real fingertip has a meaningful lateral offset, standoff distances will be off by that amount.
- ~~Depth backprojection isn't wired up yet.~~ **DONE (coded + offline-verified 2026-09-06).**
  `scan_fixture.py --capture-depth` dwells at each waypoint and dumps one raw depth `.npz`
  to `<arm>_depth_capture/` (both the orbit and `--scan-program` loops); host-side
  `tools/build_scan_cloud.py` reconstructs `hold`/`move`/`both_pointcloud.ply` offline.
  Diagnostic only — nothing downstream reads the clouds. Still needs a real depth stream to
  validate against (hardware session). See
  [`fixture_scan_depth_capture_session_2026-09-06_handoff.md`](fixture_scan_depth_capture_session_2026-09-06_handoff.md).
- **The RealSense camera pipeline was not running** during this session's live check — only
  `/left/ee_pose`/`/right/ee_pose` were live (confirmed correct `frame_id`: `lbr_one_link_0`).
  `fixture_tracker.py`'s RGB/CameraInfo decode path (`_img_to_numpy_bgr`, QoS) is written and
  imports cleanly in the real `vision` container, but has never seen a real frame.
- **`~/fixture-relocation-scan` is not bind-mounted into the `vision` container** — see the
  quickstart's environment notes for the `docker cp` vs. container-recreate tradeoff.
- **No end-to-end run yet**: no real ArUco lock-on, no real orbit scan, no real
  `run_corrected_plan.sh` execution. See the test protocol.
- **Execution-time marker tracking is not implemented (open TODO, 2026-09-07).** The whole
  flow is one-shot: a start-of-session lock-on writes `fixture_pose_correction.json`, the
  patcher bakes a static SE(2) offset into `motion.pkl`, and the executor plays that back
  with no further correction. If the (screwed-down) fixture shifts mid-run the rest of the
  plan is wrong by that amount. Future work: a live `T_base_board` subscriber
  (`fixture_relocation_scan.fixture_tracker.ArucoFixtureTracker`) feeding an online update
  to `pickup_q_hold` / `pickup_q_move` (or a servo offset) in the executor path — logic
  belongs in `patch_motion_for_fixture_correction.py`. Also in `docs/TODO.md`.

## 6. Safety

`scan_fixture.py` is the only file that can command real robot motion (via
`CartesianImpedanceDualArmClient.move_to_cartesian`/`move_to_joint_compliant`), and
`hardware_plan_executor_node`/`plan_executor_node` obviously can. Never run either against the
real rig without a person present, hands near the e-stop, and the correction magnitude sanity-
checked first (`fixture_pose_correction.json`'s `dx_m`/`dy_m`/`dyaw_rad` should be small — the
patcher itself refuses anything past 15 cm / 30°, but "under the limit" isn't the same as
"looked at it"). See `lbr_dual_arm_pdz_bringup/SAFETY_TUNING.md` for the three independent
safety layers (controller trajectory abort, `CommandGuard`, the KUKA cabinet's own safety
config) that exist below this feature regardless.
