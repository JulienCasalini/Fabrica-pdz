# Online hover correction handoff — 2026-09-07

## Outcome

Fixture relocation is now applied before the robot descends to a part. Each pickup has
an explicit corrected hover 5 cm above its corrected grasp, a corrected vertical descent,
and a lift that retraces the descent. The ROS executor remains generic: a launch wrapper
patches and validates a scratch plan before invoking it.

Task 7 is intentionally open. Do not interpret this handoff as hardware acceptance or as
full-scene collision/singularity certification.

## Runtime sequence

```text
nominal free-space travel
        |
        v
corrected pre-grasp hover (grasp + 5 cm world Z)
        |
        v
corrected vertical descent
        |
        v
close gripper at corrected grasp
        |
        v
corrected vertical lift (reverse descent)
        |
        v
blend into ordinary transport
```

The fixture transform is measured online before plan execution. Fabrica applies it to a
new scratch copy of the plan; the source log is not modified.

## Why the old behavior was wrong

The legacy command labels identify gripper actions and broad transport phases, but do not
reliably identify the geometric start of a pickup descent. In particular, motions 15 and
32 in `plumbers_block_new_3` contain no distinct nominal vertical descent boundary even
though they belong to pickups. Correcting only a grasp-tied waypoint could therefore move
the robot after it had already approached the nominal fixture location.

The fix treats the hover as a semantic boundary. It reconstructs the final approach,
descent, grasp, lift, and outgoing continuity around that boundary rather than patching a
late waypoint in isolation.

## Five legacy pickups

The checked-in legacy manifest is bound to the exact source `motion.pkl` hash. Its pickup
mapping is:

| Part | Approach motion | Legacy hover waypoint | Close motion | Lift / continuation |
|---:|---:|---:|---:|---:|
| 2 | 5 | 235 | 6 | 7 / 91 |
| 3 | 9 | 272 | 10 | 11 / 95 |
| 1 | 15 | none distinct | 17 | 18 / 100 |
| 0 | 23 | 189 | 24 | 25 / 96 |
| 4 | 32 | none distinct | 34 | 35 / 101 |

For all five pickups, including parts 1 and 4, the runtime patcher constructs a new hover
exactly 5 cm above the corrected grasp. The absence of a distinct legacy waypoint is no
longer used as evidence that a pickup lacks a descent.

## Files changed

### Fabrica plan generation and semantics

- `planning/robot/motion_plan_arm.py` records generated path-section counts.
- `planning/run_motion_plan.py` records section indices and emits
  `motion_semantics.json` beside generated plans.
- `planning/utils/motion_semantics.py` defines, validates, writes, and loads canonical
  pickup semantics, with a hash-bound legacy fallback.
- `planning/legacy_fixture_boundaries/plumbers_block_new_3.json` defines the five legacy
  pickup boundaries for the current plan.
- `planning/tools/detect_legacy_pickup_boundaries.py` supports diagnostic inspection of
  old plans; it is not used to guess boundaries during execution.

### Runtime correction

- `planning/utils/fixture_correction_paths.py` implements corrected 5 cm hovers, vertical
  Cartesian sampling, approach retargeting, and outgoing blending.
- `planning/patch_motion_for_fixture_correction.py` loads semantics, applies the measured
  fixture transform, solves corrected IK, replaces descent/lift geometry, checks the
  result, and writes `motion.pkl` plus `correction_report.json` to a new directory.
- `planning/tools/validate_corrected_fixture_plan.py` performs offline FK validation on
  the serialized corrected plan.

### Execution

- `lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh` invokes the Fabrica patcher,
  verifies successful report status, source hash, and every pickup result, then starts
  the selected ROS executor against the scratch plan.

### Tests and documentation

- `planning/tests/test_fixture_correction_paths.py`
- `planning/tests/test_motion_semantics.py`
- `planning/tests/test_legacy_fixture_boundaries.py`
- `planning/tests/test_fixture_correction_runtime.py`
- `docs/online_hover_correction_verification.md`
- `docs/live_fixture_relocation_quickstart.md`
- `docs/live_fixture_relocation_implementation_plan.md`
- `plans/online_hover_correction/01-*.md` through `07-*.md` in
  `fixture-relocation-scan`

## Operator workflow

1. Wire and bring up the robot, cameras, controllers, and optionally the grippers.
2. Detect the fixture markers and produce
   `fixture/fixture_pose_correction.json`. Stop and review the per-arm agreement and
   transform magnitude.
3. Use the wrapper with a fresh scratch directory:

   ```bash
   LOG=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3
   SCRATCH=/tmp/plumbers_block_new_3_corrected_$(date +%Y%m%d_%H%M%S)
   EXECUTOR=fri_cartesian_impedance_plan_executor_node \
     ~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh \
     "$LOG" "$SCRATCH" --time-scale 2.5
   ```

4. Perform the first hardware trial without `--gripper` and at reduced speed. Observe
   all five pickups: lateral/yaw alignment must finish at the hover, descent must be
   vertical, and lift must begin without a jump.
5. Repeat with the gripper only after the arm-only run is accepted.

For a patch-only offline check:

```bash
cd ~/Fabrica-pdz
python -m planning.patch_motion_for_fixture_correction \
  --log-dir "$LOG" \
  --assembly-dir assets/fabrica/plumbers_block \
  --correction "$LOG/fixture/fixture_pose_correction.json" \
  --out-dir "$SCRATCH"
python -m planning.tools.validate_corrected_fixture_plan \
  --source-log-dir "$LOG" --corrected-dir "$SCRATCH"
```

## Validation completed

- Eight path/semantics/legacy tests passed.
- Three mocked runtime failure tests passed, covering IK failure, branch drift, and
  collision rejection.
- The real current correction (`dx=-4.511 mm`, `dy=-4.907 mm`,
  `dyaw=0.3989 degrees`) patched all five pickups.
- Maximum observed least-motion IK drift was 2.68 degrees; the other pickups were at or
  below 1.32 degrees.
- Serialized-plan FK validation passed all five pickups. Hover height was 5 cm, XY
  endpoint errors were effectively zero, and descent/lift continuity checks passed.
- The ROS wrapper passed an end-to-end dry run using a fake executor.

No real controller or gripper execution was performed during this implementation.

## Task 7 — open safety work

The existing guards reject excessive fixture transforms, bad metadata, IK failure,
large branch changes, discontinuities, endpoint mismatch, and the collision checks
currently exposed by the patcher. Future work must add:

- dense full-scene collision validation for both arms, fixture, held part, and environment;
- explicit manipulability/singularity thresholds along every new sample;
- joint velocity/acceleration and controller-limit validation after retiming;
- STOMP (or equivalent) recovery when retargeting or blending cannot produce a safe path;
- real-hardware acceptance with an arm-only slow run before gripper enablement.

Keep `plans/online_hover_correction/07-add-singularity-and-full-path-safety.md` open until
those items are implemented and tested.

## Working-tree note

These changes were made in already-dirty working trees and were not committed as part of
the task. Review repository status carefully and preserve unrelated local work when
forming commits.
