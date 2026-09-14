# Lift-to-continuation seam fix handoff — 2026-09-14

## Original problem

Running:

```bash
scripts/live_fixture_relocation/03_corrected_plan.sh \
  --plan plumbers_block_new_3 --gripper --yield
```

produced executor output including:

```text
[lbr_one] blending oversized jump before waypoint 508 (lbr_one_A4: +2.7 deg)
[lbr_one] accel bound stretched 21/509 segments
[lbr_one] transport (509 waypoints, part=2), holding lbr_two at its current position
```

The concern was that the combined controller might hold `lbr_two` at an old planned pose.
That log wording is imprecise when the executor uses its default commanded seam anchor, but it
was not the source of the reported jump: waypoint 508 is an internal `lbr_one` lift waypoint.

## Diagnosis

The actual execution plan matching the 509-waypoint message was:

```text
/tmp/plumbers_block_new_3_corrected_20260914_152553_execution/motion.pkl
```

The 509-waypoint lift is `motion[7]` (`hold` / `lbr_one`, carrying part 2). Its next same-arm
motion is `motion[30]` (`hold` / `lbr_one`, `switch`). Although the fixture-correction patcher
created a Cartesian, pose-accurate lift blend, its final IK configuration could be on a
different redundant-IK branch from `motion[30][0]`. The executor would therefore have to make a
new synthetic seam bridge at that later goal.

For part 2 the former configuration jump was:

| Joint | Lift endpoint -> continuation waypoint 0 |
|---|---:|
| A1 | +16.62 deg |
| A2 | +9.85 deg |
| A3 | -36.43 deg |
| A4 | 0.00 deg |
| A5 | +33.05 deg |
| A6 | +4.81 deg |
| A7 | -18.20 deg |

Maximum absolute jump: **36.43 deg on A3** (joint-space L2 distance 0.979 rad).

The same defect existed at all corrected lift/continuation seams:

| Lift motion -> continuation motion | Former max joint jump |
|---|---:|
| `7 -> 30` (hold, part 2) | 36.43 deg (A3) |
| `11 -> 12` (move, part 3) | 49.37 deg (A3) |
| `18 -> 19` (move, part 1) | 82.19 deg (A3) |
| `25 -> 26` (move, part 0) | 43.35 deg (A3) |
| `35 -> 36` (move, part 4) | 192.24 deg (A6) |

## Change made

Modified `planning/patch_motion_for_fixture_correction.py`:

1. Added `_bridge_lift_to_continuation()`.
2. After the existing Cartesian/IK lift blend, it appends a linear joint-space bridge to the
   exact original continuation waypoint 0.
3. The bridge limits every joint increment to at most 0.5 deg.
4. The complete expanded lift/departure path is run through the patcher's existing collision
   check before it can be written.
5. A runtime exact-endpoint check fails closed if the bridge cannot end at the continuation
   waypoint.
6. `correction_report.json` now includes seam-continuity and bridge-size metrics.

The correction report's existing `lift_transform_blend_continuity_rad` only describes the
internal join into the Cartesian blend; it did not previously validate the blend's endpoint
against the next motion entry. The new `lift_continuation_continuity_rad` field covers that
missing check.

Added regression coverage in `planning/tests/test_fixture_correction_paths.py`.

## Verification

- Focused test: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 conda run -n fabrica-kuka-pdz8 --no-capture-output python -m pytest -q planning/tests/test_fixture_correction_paths.py`
  - Result: **6 passed**.
- Re-ran the real fixture-correction patcher into:
  `/tmp/plumbers_block_new_3_seam_bridge_verify_20260914`.
  - All five pickup corrections completed and passed the patcher's collision validation.
  - Every lift endpoint equals its continuation's waypoint 0 exactly (`0.000000000000 deg`).
- Part-2's former 36.43 deg seam receives 73 bridge waypoints; maximum single-joint increment
  is 0.499 deg.

## Operational note

The added bridge can make a formerly hidden branch mismatch visibly longer, especially the
former 192 deg A6 seam. This is expected: execution now traverses the configuration change as
a bounded, collision-checked trajectory rather than leaving it for a synthetic executor seam.
Review the first hardware run at a slower `EXEC_TIME_SCALE` with the e-stop ready.
