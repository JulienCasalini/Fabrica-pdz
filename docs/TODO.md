Add progress bar to generate motion after generating fixture in 
```bash
python planning/run_motion_plan_reliable.py   --assembly-dir assets/fabrica/$ASSEMBLY --log-dir "$OUT"   --optimized --seeds 0,1,2,3,4
```
Why are fixtures so large -> because top down grasps also son't vary in yaw

---

## Live fixture relocation — track marker poses live during execution (2026-09-07)

Right now the live-relocation flow is **one-shot**: `scan_fixture` lock-on ->
`fixture_pose_correction.json` -> `patch_motion_for_fixture_correction` bakes a static
SE(2) offset into a patched `motion.pkl` -> `fri_cartesian_impedance_plan_executor_node`
plays it back with **no further correction**.

TODO: during corrected-plan execution, keep tracking the wrist-camera ArUco marker /
board pose live and update the fixture pose continuously, so the plan follows the fixture
if it shifts mid-run (bump, slip, re-clamp). Needs a live `T_base_board` subscriber
(reuse `fixture_relocation_scan.fixture_tracker.ArucoFixtureTracker`) feeding an online
update to `pickup_q_hold` / `pickup_q_move` (or a servo offset) in the executor path.
Almost all the logic belongs in `planning/patch_motion_for_fixture_correction.py` /
`docs/live_fixture_relocation_handoff.md` §5.

---

## Live fixture relocation — STOMP-polish the corrected pickup approach (option B, 2026-09-07)

`patch_motion_for_fixture_correction` now (option A, done) re-solves each corrected pickup
target with a multi-seed **least-motion IK** (`_resolve_pickup_q_least_motion`, seeds
clustered on the nominal config, keep the FK-valid branch closest to nominal) and **fails
closed** if the closest branch exceeds the 300° combined seven-joint L2 guard. Candidate
ranking and interactive review remain the primary protection against undesirable branches.

TODO (option B): after the least-motion IK winner + `plan_path_straight`, **STOMP-polish**
each replanned approach path with the singularity / length / joint-limit cost — mirroring
`ArmMotionPlanner.recover_transport_path` / `_make_stomp_cost_state_fn` / `stomp_optimize`
(`STOMP_*` config knobs; `ArmMotionPlanner._metric` is already built in `__init__`). This
would deflate/de-singularize the approach when the nominal seed itself sits near a
singularity (entry `command_index 31` on that plan: STOMP `timed_out`, `converged: false`
during the *original* plan).

Blocker: `_make_stomp_cost_state_fn` needs a real `get_fns(...)` collision_fn built from the
**per-step scene** — every other part at its pose at that pickup instant, the fixture, the
table, and the parked other arm's config. The patcher does not assemble that context today
(it only does bare IK + `plan_path_straight(sanity_check=True)`). Assembling it correctly
must be reviewed before it drives the real dual-arm KUKA — a STOMP run with a wrong/empty
collision_fn would happily smooth a path straight through a part. Marker for where the code
goes: `# TODO(B)` in `planning/patch_motion_for_fixture_correction.py`.
