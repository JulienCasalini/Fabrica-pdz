# Fixture correction lift-stitching handoff — 2026-09-14

## Outcome

The corrected-lift seam in `patch_motion_for_fixture_correction.py` used to reuse the
*original, untransformed* lift waypoints past the hover point, only blending the joint-space
seam at the start and letting the far end decay back to the nominal-fixture-pose trajectory.
For a large fixture correction, that far end could sweep back through the fixture's new
position and fail collision-checking. The lift is now genuinely transformed by the fixture's
SE(2) correction, waypoint by waypoint, then Cartesian-blended into the original plan's
untouched continuation — reusing the same Slerp+DLS stepping already written for the
corrected-pickup continuation rather than adding a second implementation.

This is a design refinement of the 2026-09-07 online-hover-correction work
(`handoff_docs/online_hover_correction_handoff_2026-09-07.md`) — the hover/descent/grasp/lift
structure from that handoff is unchanged; only what happens to the lift trajectory *past* the
corrected hover is new.

Full design + requirements/testing documents:
[`agent_plans/fixture_correction_lift_stitching_improvement.md`](../agent_plans/fixture_correction_lift_stitching_improvement.md),
[`agent_plans/fixture_correction_lift_stitching_requirements_and_testing.md`](../agent_plans/fixture_correction_lift_stitching_requirements_and_testing.md).

## What changed

### Runtime correction

- `planning/utils/fixture_correction_paths.py` — new `transform_pose_by_board_delta`: applies
  the same board-native SE(2) formula already used for grasp/hover targets
  (`_apply_board_delta`) directly to a 4x4 Cartesian pose. `blend_path_from_start` is
  **no longer called** by the patcher (the old joint-space-lerp seam) but is left in place —
  still unit-tested — as it's a generic, independently useful helper.
- `planning/patch_motion_for_fixture_correction.py`:
  - `_transform_lift_remainder` — transforms each post-hover lift waypoint's FK pose by the
    fixture SE(2) correction and solves IK sequentially, seeded from the already-corrected hover
    config, mirroring `_solve_vertical_descent`'s chaining pattern.
  - `_find_continuation_arm_motion` — locates the first `arm` motion entry after the lift in
    the **original, unmutated** `paths` list (the true "where does the original plan continue"
    boundary this whole approach depends on).
  - `_blend_lift_to_continuation` — Cartesian-blends from the transformed lift's end to that
    continuation config.
  - `_continuation_candidate` (pre-existing) extended with a `return_path=True` option so the
    lift blend can reuse its Slerp+DLS stepping instead of a second implementation; its existing
    caller (`pickup_ik_candidates`) is unaffected (still gets the old `(q_active, steps)` shape).
  - `report_pickups` gained `lift_transform_waypoint_count`, `blend_waypoint_count`,
    `blend_step_count`, `continuation_motion_index`, `lift_transform_blend_continuity_rad`.
    Every existing report field is unchanged; `schema_version` stays `1`.
- The existing `_check_collision(..., label='corrected lift/departure')` call is unchanged and
  still gates the whole corrected lift segment (transform + blend) before it's written out.

### Tests (new)

- `planning/tests/test_fixture_correction_paths.py` — added transform-correctness tests
  (`transform_pose_by_board_delta` vs. an independent reference formula; zero-correction
  identity; Z preserved).
- `planning/tests/test_fixture_correction_lift_transform.py` — new file, unit tests for
  `_transform_lift_remainder`, `_find_continuation_arm_motion`, `_blend_lift_to_continuation`
  using a deterministic `LinearChain`/`ExactPositionPlanner` fake pair (no ROS/robot deps).
- `planning/tests/test_fixture_correction_lift_transform_simulation.py` — new file, in-process
  end-to-end acceptance test: runs the real `patch_motion_for_fixture_correction` against
  `logs/kuka_pdz8_cm_aruco/plumbers_block_new_3` for a sampled set of small fixture corrections,
  then re-checks the corrected lift segment for collisions at a reduced waypoint stride (every
  4th waypoint + both segment endpoints) using the same `collision_fn` the patcher itself
  builds. No ROS/Gazebo/hardware involved.

Total: 16 fast unit tests (all green, <1s) + the simulation test (15/15 samples validated,
~2m47s).

### Documentation

- `agent_plans/fixture_correction_lift_stitching_improvement.md` — added a "Verification
  against current code" section (confirming the original plan's diagnosis matched the actual
  code), 7 ordered subtasks, and an "Implementation status" section recording what's actually
  built.
- `agent_plans/fixture_correction_lift_stitching_requirements_and_testing.md` — new file: R1-R6
  requirements, a unit-test-to-requirement map, and the simulation test spec (updated in this
  session to match what was actually implemented — see Findings below).
- No changes were needed to `docs/online_hover_correction_verification.md` or
  `planning/tools/validate_corrected_fixture_plan.py` — the offline validator only checks the
  `lift_active` (reversed-descent) sub-segment up to `corrected_lift_hover_waypoint_index`,
  which is unchanged by this work; confirmed by re-running it against a freshly patched
  zero-correction plan (all five pickups still pass: hover height 5.0 cm, XY/rotation errors
  ~1e-11/1e-16).

## Findings from this session

### 1. Real lift segments are far denser than the original plan assumed

The design doc's Cost Analysis table assumed "N ≈ 5-10" lift waypoints to transform.
`plumbers_block_new_3`'s actual post-hover lift segment has **445 waypoints** — the same fine
~0.1 cm step density used for the vertical descent, not a coarse lift path. Chaining 445
sequential strict-tolerance IK solves is ~50-90x more expensive than planned. In practice this
still completed in a few seconds per pickup (15 full correction runs x 5 pickups each ≈ 2m47s
total, ~11s/sample) — not a blocker, but worth knowing if this is ported to a fixture/assembly
with an even denser or longer lift.

### 2. Direction-asymmetric reachability at this fixture's hold-arm pickup — not a code defect

A first simulation run (uniform sampling over the full 10 mm / 5° disk, no direction
restriction) hit one genuine `_transform_lift_remainder` IK failure at world-frame
`(dx_m=0, dy_m=+10mm, dyaw=+5°)`. Isolating the components:

| Correction | Result |
|---|---|
| board-x +10mm alone | succeeds |
| yaw +5° alone | succeeds |
| board-x +10mm **and** yaw +5° | **fails** (waypoint 1/445) |
| board-x -10mm **and** yaw +5° | succeeds |

Converting the failing world-frame delta into board-native coordinates (via
`world_delta_to_board_delta`'s +90°-about-Z convention: `board_dx = world_dy`,
`board_dy = -world_dx`) confirms the failing case is `board_dx=+10mm, board_dy=0` — a positive
board-x push. This lines up with the module's own docstring, which already documents the
`hold` arm's nominal pickup config for this fixture as **near-singular**; a positive-board-x
push apparently moves that near-singular wrist configuration further toward its limit when
combined with yaw, while a negative (backward) push moves it away.

**No production-code change was made for this**, per explicit direction this session — it reads
as a property of `plumbers_block_new_3`'s specific hold-arm pickup geometry, not a general
defect (the same `_transform_lift_remainder` code succeeds for backward-x, forward-y-only, and
yaw-only corrections of equal magnitude). The simulation test's default envelope was
consequently restricted to board-native x ≤ 0 (backward-only) to keep the acceptance gate
meaningful; see the requirements/testing doc's Status section for the full envelope math and
the option to investigate a production-side guard if this recurs on other fixtures.

### 3. Approach-side symmetric-transform idea (Subtask 6) — downgraded to a sidenote, not queued

Considered applying the same transform-and-blend treatment to the approach path's pre-hover
prefix, mirroring the lift fix. On inspection this isn't needed: below the hover, the approach
descent is a pure vertical line **by construction** — `vertical_pose_path` raises `ValueError`
if the hover and grasp poses it's built from don't share XY/orientation — so there's no lateral
drift possible "in the middle." The only untransformed region is the transit path *above* the
hover, which is typically well clear of the fixture (unlike the lift's far end, which can sweep
back through it). Left as a documented sidenote in the improvement plan, not queued as future
work, unless a specific transit path is known to pass close to the fixture.

## Validation performed

- 16 unit tests (deterministic, no ROS/robot/IK-solver dependency) — all pass.
- Simulation acceptance test — 15/15 samples (zero-correction + 10 random board-native draws +
  4 board-native corners, all within 10mm/5° with board-x restricted to backward-only) pass:
  patcher completes without raising, `correction_report.json` status is `validated` with every
  pickup `validation: passed`, and the strided collision re-check finds zero collisions.
- `planning/tools/validate_corrected_fixture_plan.py` re-run against a freshly patched
  zero-correction plan — still passes (unaffected by this change, as expected).
- No real controller/gripper/ROS execution was performed. This is offline/in-process Python
  validation only, matching the scope of `docs/online_hover_correction_verification.md`'s
  "Offline checks" section — the "Mock execution" and "Supervised hardware check" sections of
  that doc still apply unchanged before any real trial of this feature.

### Follow-up requirements audit — 2026-09-14

An independent implementation review against R1-R6 in
`agent_plans/fixture_correction_lift_stitching_requirements_and_testing.md` found and closed two
small gaps before re-running all focused tests:

- `_blend_lift_to_continuation` now explicitly rejects any consecutive blend joint-space step
  greater than `MAX_PICKUP_Q_DRIFT_RAD`. `_continuation_candidate` already seeds each blend IK
  solve from the previous waypoint; this added check makes the R4 branch-flip guard explicit
  across the complete blend path as well.
- A missing continuation lookup is now re-raised with the affected `part_id` and `motion_type`,
  meeting R6's diagnostic requirement while preserving the `LookupError` contract.
- The unit suite gained a discontinuous-blend test that verifies this failure names both the part
  and arm. The simulation suite now independently computes and asserts the maximum consecutive
  joint-space step over every corrected lift segment (transform plus blend).

Re-run results after these changes:

- `16 passed in 0.67s` — `test_fixture_correction_paths.py`,
  `test_fixture_correction_lift_transform.py`, and `test_fixture_correction_runtime.py`.
- `1 passed in 166.47s (0:02:46)` — the 15-sample in-process IK/collision simulation test.

The normal pytest launch was prevented before collection by an unrelated installed ROS
`launch_testing` pytest plugin importing unavailable `lark`. Both commands were run with
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`, which disables third-party auto-loaded plugins only; the
project's test code and dependencies remained unchanged.

## Environment note

`ArmMotionPlanner.__init__` needs a trimesh boolean-mesh backend (blender or OpenSCAD) to build
its collision box mesh; neither was installed on this machine at the start of this session,
which blocked *any* full patcher run (confirmed pre-existing: `test_recover_transport.py` fails
identically, unrelated to this work). Installed `openscad` via `apt-get` (user-run, with sudo)
partway through this session to unblock the smoke test and simulation test. If this recurs on a
fresh checkout/machine, `sudo apt-get install -y openscad` is the fix.

## Working-tree note

These changes were made in an already-dirty working tree (this entire fixture-correction
feature, including `patch_motion_for_fixture_correction.py` itself, is untracked/uncommitted —
confirmed via `git status`) and were not committed as part of this session. Review repository
status carefully before forming any commit.

## Open items

- Task 7 (full-scene dense collision, manipulability/singularity thresholds, STOMP recovery) —
  unchanged, still open, tracked in `docs/online_hover_correction_verification.md` and the
  2026-09-07 handoff.
- The board-x/near-singularity direction asymmetry (Finding 2 above) is not encoded as a
  production guard. If it recurs on another fixture, that's the point to reconsider one.
