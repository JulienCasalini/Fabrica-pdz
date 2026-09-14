# Live fixture relocation — session handoff 2026-09-07 (first calibrated hardware run)

First end-to-end run of the whole loop on the real dual-arm KUKA/PDZ rig with a **fresh
hand-eye calibration** and the **servo grippers armed**: recalibrate → start-of-session
lock-on → correction → patch → play the corrected plan. Plan `plumbers_block_new_3`.

Supersedes the container-based flow in
[`live_fixture_relocation_session_2026-09-05_handoff.md`](live_fixture_relocation_session_2026-09-05_handoff.md).
Companion: [`live_fixture_relocation_quickstart.md`](live_fixture_relocation_quickstart.md)
(rewritten same day to this flow),
[`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md).

---

## 1. Outcome

- **Recalibration applied and verified.** New flange→camera extrinsics from
  `~/fixture-relocation-scan/tools/camera_transforms_recalibrated.yaml` (`left` 1.86° / 9.41 mm,
  reproj 1.89→1.04 px; `right` 1.55° / 10.49 mm, reproj 3.47→1.01 px) written into
  `~/Masterthesis-vision/config/camera_extrinsics_realsense.yaml` (`realsense_1` / `realsense_2`
  blocks only) **and** `~/fixture-relocation-scan/tools/camera_transforms.yaml`. Old values
  backed up alongside as `*.bak_20260907T093851`. `realsense_nominal` / `zed2i_1` /
  `realsense_2_initial_guess_cad` left untouched.
- **Scan ran host-native** (not the `vision` container). RealSense driver on the host via
  `~/Masterthesis-vision/scripts/launch_host_realsense.sh`; scan in the `fabrica-kuka-pdz8`
  conda env with `~/franka_ros2_ws` sourced (`fixture_relocation_scan.jtc_arm_motion` now
  imports `lbr_dual_arm_pdz_bringup.plan_executor_node`, which the container can't provide).
- **Start-of-session lock-on only, no full scan** (user's call — fixture is screwed down,
  ~nominal). Per arm: `run_viewpoint_planner` (host, no motion) → truncate the scan program
  to viewpoint 0 → `scan_fixture --scan-program <1vp> --no-capture-depth` (drives that one
  lock-on viewpoint, averages, writes `<arm>_board_pose.json`, no orbit) → `combine_into_correction`.
- **Correction:** hold board pose reproj 0.66 px, move 0.70 px. Combined
  `dx −5.0 mm, dy −5.1 mm, dyaw +0.60°`; per-arm dx agreed to 0.1 mm, **dyaw disagreed 1.2°**
  (hold +1.19° vs move +0.02°; rs1 was running ~5–10 Hz). Operator **zeroed the yaw** — kept
  `dx/dy`, set `dyaw_rad = 0`; the computed value is preserved in
  `fixture_pose_correction.json` as `dyaw_rad_computed`, and a backup
  `fixture_pose_correction_computed_*.json` sits next to it.
- **Patcher bug found and fixed (option A) — see §2.** The bare patch produced pickup joint
  targets up to **166° / 253°** off nominal for a 5 mm / 0° correction (IK-branch flips near a
  singular nominal). After the fix all 5 targets nudge **0.98°–4.03°**.
- **Corrected plan played** with `fri_cartesian_impedance_plan_executor_node "$SCRATCH"
  --time-scale 2.5 --gripper`. Both **corrected pickups executed cleanly and grasped**
  (`state='holding'`): hold pickup (entry 5, 310 wp) → grasp part 2; move pickup (entry 9,
  334 wp) → grasp part 3. Every arm goal logged `no seam step`. **Then, during the UNCHANGED
  carry of part 3 (entry 11, byte-identical to the offline plan), the move arm clipped a part**
  — it could not follow the commanded path and ended ~127° off in A7; the next segment
  aborted (`RCLError`). Rig recovered fine.
  - Likely cause: the corrected grasp is ~1° off nominal and the ~1° real fixture yaw was
    zeroed, so part 3 is held slightly skewed; the offline carry path has tight clearances and
    was collision-checked for the nominal grasp. The corrected-approach feature itself worked;
    the failure is downstream propagation of a small grasp offset into an unchanged segment.

## 2. Code change this session — `planning/patch_motion_for_fixture_correction.py` (option A)

Was: one `run_motion_plan.get_pickup_arm_q` per pickup target (returns the *first* converging
IK restart, not the closest branch) + `ArmMotionPlanner.plan_path_straight` for the approach
(re-solves each interpolated pose with unregularized 20-restart IK seeded from the previous
waypoint). Near a singular nominal both flip IK branches.

Now:
- **`_resolve_pickup_q_least_motion`** — solves the corrected-pickup IK from
  `N_PICKUP_IK_SEEDS = 10` seeds clustered on the nominal config (one local solve each,
  `n_restart=3`, no 20-step noise walk), keeps the FK-valid solution **closest to nominal in
  joint space**. **Fails closed** if the closest valid branch is still > `MAX_PICKUP_Q_DRIFT_RAD`
  (25°) from nominal — a small fixture correction must not need a branch flip. Prints per-target
  drift; warns > 10°.
- **`_retarget_approach_path`** — replaces `plan_path_straight`. Keeps the offline-validated
  original approach *shape* and ramps the small joint offset `(corrected − nominal)` linearly
  along it, so the path ends exactly on the corrected config, same branch, no setpoint step.
  Still runs the straight-line collision sanity check.
- Re-patch of `plumbers_block_new_3` (correction above): 5 entries changed (hold pickup + 4
  move pickups), endpoint drifts 0.98/1.22/1.11/0.98/4.03°, waypoint counts unchanged, 0
  joint-limit violations, collision-clean, everything else byte-identical.

**Option B (TODO, not done):** STOMP-polish each retargeted approach with the
singularity/length/limit cost (mirror `ArmMotionPlanner.recover_transport_path` /
`_make_stomp_cost_state_fn` / `stomp_optimize`). Blocker: needs a real per-step-scene
`get_fns` collision_fn (other parts at their current poses, fixture, table, parked other arm)
that the patcher does not assemble yet — must be reviewed before it drives the KUKA. Marker:
`# TODO(B)` in the patcher; write-up in `docs/TODO.md`.

## 3. Motion tuning that was needed

- **Scan lock-on:** `scan_fixture ... --jtc-time-scale 4`. At the default (ts=1) the idle-arm
  park tripped a cabinet protective stop on `lbr_two` (`_timed_waypoints` targets 0.3× the
  med7 max velocity at 30 FPS ≈ 29°/s — too brisk for the FRI cartesian-impedance path monitor
  on a ~10–15° swing). ts=4 → gentle, clean.
- **Cycle the JTC between arms.** `ros2 control set_controller_state joint_trajectory_controller
  inactive` then `active` so `state.desired == actual` on both arms before the second lock-on
  (the first arm's move + impedance droop leaves `move`'s seam ~1–8° stale → the executor
  falls back to measured-pose anchoring, the mode that faults). After a cycle it stayed on the
  "commanded" anchor (`no seam step`) throughout.
- **Corrected-plan execution:** `--time-scale 2.5` (first pass; can raise later). Ran clean
  including a 43° first-move-to-init blend.

## 4. Exact state of the world

Running (host):
- `~/Masterthesis-vision/scripts/launch_host_realsense.sh` — tmux `mv_host_realsense`,
  RealSense driver + rectification. **rs1 was ~5–10 Hz** (USB 2.x fallback suspected —
  reseat / different USB-3 port); rs2 ~30 Hz.
- `ros2 launch lbr_dual_arm_bringup hardware.launch.py` — FRI + combined 14-joint JTC + broadcaster.
- `ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=hardware use_cartesian_impedance:=true`.
- Servo grippers: `source ~/gripper/ros2/servo_gripper/setup_gripper_env.sh` +
  `ros2 launch servo_gripper dual_grippers.launch.py` (own terminal). `/left` + `/right`
  `gripper_controller/{open,close,calibrate}`.
- `vision` container — up but **unused** this session.

Artifacts in `~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/`:
- `hold_board_pose.json` / `move_board_pose.json` — 2026-09-07 lock-on, reproj 0.66 / 0.70
- `fixture_pose_correction.json` — `dx −5.04 mm, dy −5.09 mm, dyaw 0` (`dyaw_rad_computed` 0.0105 rad)
- `fixture_pose_correction_computed_20260907T*.json` — pre-zero backup
- `scan_program_hold.json` / `scan_program_move.json` — full 8-vp programs (regenerated today)
- `scan_program_hold_lockon.json` / `scan_program_move_lockon.json` — truncated to viewpoint 0
- Patched plan: `/tmp/plumbers_block_new_3_corrected_A2_20260907_105947/motion.pkl`

## 5. Next steps

| # | Item |
|---|---|
| 1 | **The entry-11 carry clip.** Decide: (a) re-run the lock-on with rs1 at a healthy frame rate and *keep* the measured yaw instead of zeroing it; (b) widen the offline carry-path clearances for `plumbers_block_new_3`; (c) accept a partial run (the corrected pickups are the deliverable) and hand-recover. Root-cause first — was it part 3 into another part, into the fixture, or into hold's part 2? |
| 2 | **rs1 frame rate** — reseat / move to a USB-3 controller; want ≥ 25 Hz on `color/image_rect` before trusting a single-viewpoint yaw estimate. |
| 3 | **Option B (STOMP polish)** — see §2 / `docs/TODO.md`. |
| 4 | **Live marker tracking during execution** — separate open TODO (`docs/TODO.md`, `live_fixture_relocation_handoff.md` §5): the correction is one-shot at session start. |
| 5 | Fold the JTC-cycle + `--jtc-time-scale 4` + `--time-scale 2.5` defaults into the protocol / a wrapper so they aren't re-derived each run. |
