# Lift-to-continuation joint-space replan handoff — 2026-09-14

Supersedes `handoff_docs/lift_continuation_seam_fix_handoff_2026-09-14.md` for the
lift-to-continuation seam specifically: that handoff's fix (a linear joint-space *bridge*
appended after a Cartesian-stepped IK blend) is what actually produced the hardware failure
below. This handoff replaces both the Cartesian blend and that bridge with a single joint-space
plan.

## Hardware failure this fixes

Two live runs of `scripts/live_fixture_relocation/03_corrected_plan.sh` on `plumbers_block_new_3`
(hold arm, part 2 pickup) tripped a KUKA SmartPad **path deviation** safety stop, reproducibly, at
the very end of the 509-waypoint "hold pickup part 2" transport:

- `logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/relocation_runs/03_corrected_plan_20260914_145232.log`
- `logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/relocation_runs/03_corrected_plan_20260914_152553.log`

Both logs show an identical cluster of 12 consecutive "oversized jump" warnings on `lbr_one_A4`,
waypoints 497-508 (the array's tail), with the per-waypoint jump **growing monotonically**
2.0deg -> 2.7deg.

## Root cause

That tail is the lift->continuation splice produced by `_blend_lift_to_continuation()` in
`planning/patch_motion_for_fixture_correction.py`. It reconnected the corrected lift's endpoint
back to the *original, untouched* plan's next segment by walking a fixed-size **Cartesian** path
(`CONTINUATION_MAX_TRANSLATION_CM = 1.0`, `CONTINUATION_MAX_ROTATION_DEG = 1.0`) and solving
per-step IK via damped least squares. Equal Cartesian steps through a poorly-conditioned/
near-singular region of this arm's workspace forced disproportionately large (and growing)
per-step *joint* motion -- exactly the observed A4 pattern.

`MAX_PICKUP_Q_DRIFT_RAD = radians(300)`, the one guard that could have caught this, is shared
with two other, legitimately macro-scale checks (whole-pickup IK correction vs. nominal, ~10-30
deg normal) and is far too loose to fire on a moderate-but-fast per-step blowup like this.

Collision-checking was confirmed **not** a factor for this segment (the two arms are far apart
during this reconnect), which ruled out reusing the dual-arm/scene-mesh-aware call shape.

Ruled out along the way: payload weight, inter-arm collision, a stale idle-arm home-position
seam anchor in `lbr_dual_arm_pdz_bringup/plan_executor_node.py` (traced and confirmed accurate),
and `plan_path_straight` (same Cartesian-interpolation failure mode, not a fix).

## Fix

Replaced the Cartesian-stepped reconnect with the codebase's existing joint-space RRT-Connect +
STOMP planner, `ArmMotionPlanner.plan_path_with_grasp()`
(`planning/robot/motion_plan_arm.py:1074`) -- the same method `run_motion_plan.py` already uses
to build every other part-in-hand transport segment in this plan -- called with an **empty
scene** (`move_pickup_mesh=None`, `still_meshes=[]`, `arm_chain_other=None`; the two arms are
confirmed far apart here, so no meshes are needed). Planning directly in joint space (the goal is
`continuation_q_full`, not a pose to re-solve) means a Cartesian-conditioning blowup structurally
cannot happen, and the underlying `rrt_connect` goal tree is seeded exactly at `q_goal_active`
(`planning/path/rrt_connect.py:47`), so the returned path's tail lands exactly on the goal with no
IK-branch ambiguity. `_bridge_lift_to_continuation()` (the seam-fix handoff's own change, above)
is therefore deleted along with `CONTINUATION_MAX_JOINT_STEP_RAD`, its only constant.

### Two bugs caught before this could work at all

1. **`optimize_singularity=None` does not enable STOMP inside `ArmMotionPlanner`.** The
   `None -> follow STOMP_ENABLED` resolution only exists in `run_motion_plan.py`'s wrapper
   (`opt_sing = STOMP_ENABLED if optimize_singularity is None else bool(optimize_singularity)`,
   `run_motion_plan.py:126-127`). Inside `plan_path_with_grasp` itself, `optimize_singularity`
   gates `recover_transport_path` (STOMP's entry point) directly at `:1387` via `if
   ((optimize_singularity or inflation_mode) and ...)` -- `None` is falsy in Python, so passing it
   silently disables STOMP instead of enabling it. Fixed by importing `STOMP_ENABLED` from
   `planning.config` and passing it explicitly.
2. **Gripper ratio.** The lift/continuation happens with the part already grasped (gripper
   closed) -- the call must pass `close_ratio`, not the pre-grasp `open_ratio` that was in local
   scope earlier in the function. `close_ratio` is computed a few lines below the blend call
   originally; moved it above so the blend can use it.

### A third issue found only after a live rerun (this session)

Re-running `03_corrected_plan.sh` after the fix above hit a **new** failure, offline-reproduced
with the exact same inputs
(`--correction fixture/fixture_pose_correction.json --approved-candidates
fixture/approved_pickup_candidates_20260914_162419.json`):

```
RuntimeError: [patch_motion_for_fixture_correction] lift-to-continuation plan failed for part 4 (move arm)
```

With `verbose=True` temporarily on that call:

```
[plan_path_with_grasp] start is within buffer
[plan_path_with_grasp] start collision details (buffered): collision detected: arm self-intersection
[plan_path_with_grasp] start collision details (exact): no collision detected
[plan_path_with_grasp] start retract exact collision details: collision detected: arm self-intersection
[plan_path_with_grasp] failed to plan collision-free start retract
```

The blend's start config (the transformed lift's last waypoint) sat inside the arm's own
**self-collision buffer margin** -- not an actual collision. My first version of this fix passed
`retract_start`/`retract_goal` computed via `get_back_retract_dir()` (mirroring the normal
transport call in `run_motion_plan.py`), a task-space "back away from a grasp/support surface"
direction. There is no support surface here (empty scene) -- retreating along that direction ran
the arm straight into real self-collision, so the scripted retract failed and
`plan_path_with_grasp` returned `None`.

**Fix:** dropped `retract_start`/`retract_goal` (and the now-unused `get_back_retract_dir`
import) from this call entirely. `plan_path_with_grasp` already has a built-in fallback for
exactly this case (`motion_plan_arm.py:1250-1255`): when an endpoint can't clear the buffer, it
re-checks the *whole* segment with unbuffered/exact collision instead of failing outright --
correct behaviour for a buffer-marginal-but-collision-free reconnect point, and not something
this fix needed to add.

## Files changed

- `planning/patch_motion_for_fixture_correction.py`
  - `_blend_lift_to_continuation()` rewritten: takes `continuation_q_full` (not a pose),
    `close_ratio`, `seed`/`target_idx` (for a deterministic `optimize_rng`); calls
    `plan_path_with_grasp` with an empty scene, `optimize_singularity=STOMP_ENABLED`, no
    retract directions.
  - `_bridge_lift_to_continuation()` deleted (dead once the blend lands exactly on
    `continuation_q_full`).
  - `CONTINUATION_MAX_JOINT_STEP_RAD` constant deleted (its only use was the deleted bridge).
  - Call site: dropped the FK-pose recompute for the continuation target; moved `close_ratio`
    above the blend call; simplified `corrected_lift`'s `np.vstack` (no more `seam_bridge_active`
    term); `report_pickups` dropped `blend_step_count`/`seam_bridge_waypoint_count`/
    `seam_bridge_max_step_rad` (those fields' source data no longer exists), kept
    `blend_waypoint_count`.
  - `_continuation_candidate()` is untouched and still used, at its original small Cartesian
    scale, by `pickup_ik_candidates()` for the nominal-to-corrected pickup IK continuation --
    only its use as the lift/continuation *blend* mechanism went away. Its docstring reference to
    the now-removed use was corrected.
- `planning/tests/test_fixture_correction_paths.py` — removed
  `test_lift_continuation_bridge_has_exact_seam_and_small_joint_steps` and its
  `_bridge_lift_to_continuation` import (the function no longer exists).
- `planning/tests/test_fixture_correction_lift_transform.py` — `BlendLiftToContinuationTests`
  rewritten around a `MagicMock` for `plan_path_with_grasp` instead of the old Cartesian-IK
  pass-through fakes: checks the empty-scene call shape (`move_pickup_mesh=None`,
  `still_meshes=[]`, `arm_chain_other=None`, no `retract_start`/`retract_goal`), that
  `close_ratio` is forwarded as `open_ratio`, that `optimize_singularity=STOMP_ENABLED`, that a
  `None` return raises `RuntimeError` naming the part/arm, and that `optimize_rng` is
  deterministic in `(seed, target_idx)`.
  `planning/tests/test_fixture_correction_lift_transform_simulation.py` needed no code changes
  (imports only `MAX_PICKUP_Q_DRIFT_RAD` and the public `patch_motion_for_fixture_correction`
  entry point) but see the runtime-cost note below.

## Verification performed

- `python -m py_compile` and a real `import planning.patch_motion_for_fixture_correction` both
  clean.
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 conda run -n fabrica-kuka-pdz8 --no-capture-output python -m
  pytest -q planning/tests/test_fixture_correction_paths.py
  planning/tests/test_fixture_correction_lift_transform.py
  planning/tests/test_fixture_correction_runtime.py` -> **16 passed**.
- Reproduced the original bug offline (no `--approved-candidates`) against
  `logs/kuka_pdz8_cm_aruco/plumbers_block_new_3`: all 5 pickups complete;
  `lift_continuation_continuity_rad` is `0.0` for all 5; the former failure tail (waypoints
  ~497-508 of `motion[7]`) is now flat (~0.01 deg steps, no growing pattern); overall max
  per-waypoint joint step across all 5 corrected transports stayed in the 1.6-4.0 deg range with
  no monotonic escalation.
- Reproduced the **part-4 self-collision-buffer failure** offline with the exact
  `--approved-candidates approved_pickup_candidates_20260914_162419.json` from the live run that
  hit it; confirmed root cause via a temporary `verbose=True`; confirmed the retract-removal fix
  resolves it (all 5 pickups complete, `lift_continuation_continuity_rad = 0.0` for all 5,
  including part 4).
- Did **not** re-run `planning/tests/test_fixture_correction_lift_transform_simulation.py`'s
  15-sample acceptance test to completion -- see cost note below. A single full patcher run
  (5 pickups, no approved-candidates) was timed directly instead (see below) and used as the
  stand-in for "does the real end-to-end path still work," which it does.
- No hardware run performed this session. Per the project's existing safety gate, the next step
  is `03_corrected_plan.sh` through `[3/6]` (still no motion) and then `[6/6]` on hardware with
  the user present and e-stop ready.

## Open items / cost note

**The joint-space replan is significantly slower than the Cartesian blend it replaces.** A single
full `patch_motion_for_fixture_correction` run (5 pickups, real correction file, no
`--approved-candidates`) took **~2m1s** this session, versus the ~11s/sample (2m47s for 15
samples) the prior Cartesian-blend implementation logged in
`handoff_docs/fixture_correction_lift_stitching_handoff_2026-09-14.md`. That's expected --
RRT-Connect + STOMP does real collision-aware joint-space search per pickup instead of a closed-
form Cartesian step -- but it means:

- `test_fixture_correction_lift_transform_simulation.py`'s 15-sample acceptance test, which
  worked in ~3 minutes under the old code, now needs on the order of **~20-30 minutes** to
  complete and was not re-run to a finish in this session (a `timeout 580` attempt did not
  finish). Whoever picks this up next should either budget for the longer run or consider
  reducing `N_RANDOM_SAMPLES`/switching to a coarser corner-only envelope if this needs to stay
  in a fast CI-style loop.
- If this patcher is ever run on a machine/CI budget that assumed the old ~11s/sample cost,
  expect timeouts.
- Task 7 (full-scene dense collision, manipulability/singularity thresholds) is still open and
  unrelated to this change, tracked in `docs/online_hover_correction_verification.md` and the
  2026-09-07 handoff.
- The board-x/near-singularity direction asymmetry noted in
  `handoff_docs/fixture_correction_lift_stitching_handoff_2026-09-14.md` (Finding 2) is still not
  encoded as a production guard; unrelated to this fix.

## Operational note

Review the first post-fix hardware run at a slower `EXEC_TIME_SCALE` with the e-stop ready, same
as prior handoffs recommend. The self-collision-buffer edge case found for part 4 in this session
was specific to that particular approved-candidate selection (`approved_pickup_candidates_
20260914_162419.json`); the general lesson (no `retract_start`/`retract_goal` for a scene-less
blend) should hold for other pickups/fixtures, but a fresh MoveIt-reviewed candidate set for a
different fixture could still expose new joint-space-planning edge cases this session did not
sample.
