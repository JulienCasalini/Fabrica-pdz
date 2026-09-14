# Fixture Correction Lift Stitching: Proposed Improvement

## Executive Summary

The current `patch_motion_for_fixture_correction.py` reuses old lift waypoints without transforming them for the fixture's new position. This is fragile: large fixture corrections can cause collisions with the fixture.

**Proposal:** Transform the lift trajectory by the fixture correction, then blend the end back to the original plan's continuation. This maintains robustness while reusing the original free-space motion.

---

## Verification against current code (2026-09-14)

Re-read against `planning/patch_motion_for_fixture_correction.py` (897 lines) as it stands
today. The diagnosis below is **confirmed accurate**, with two clarifications the original
draft under-specified:

1. **Line numbers**: the quoted block is `patch_motion_for_fixture_correction.py:795-805`
   (the file has grown slightly; `_check_collision` for the lift is now at line 803-805, not
   804 alone). Re-anchor citations to function/variable names, not line numbers, since this
   file is actively edited.
2. **`blend_path_from_start` is not a no-op today** (`planning/utils/fixture_correction_paths.py:47-53`):
   it already linearly ramps the *whole* `original_lift[lift_hover_i:]` segment from
   `corrected_hover_active` (ramp=1.0) at its start down to the **unmodified** original
   waypoint (ramp=0.0) at its end. This is exactly the mechanism the plan describes as
   "reuses old lift waypoints without transforming them" — worth stating explicitly because a
   reviewer skimming `blend_path_from_start`'s name alone could assume it already does more
   than a joint-space linear interpolation. It performs **no Cartesian reasoning, no SE(2)
   awareness, and no fixture geometry check** — the interpolation is a pure joint-angle lerp
   between two configurations that happen to be FK-close at the seam and FK-nominal at the
   tail.
3. **The approach side has the mirror-image issue**, and the plan doesn't mention it:
   `retarget_path_endpoint` (used at `patch_motion_for_fixture_correction.py:784` to build
   `incoming_prefix`) ramps `original_approach[:prefix_end+1]` from the **original** waypoint
   at its start (ramp=0.0) to `corrected_hover_active` at its end (ramp=1.0). Symmetric risk:
   the early part of the incoming approach is barely nudged toward the corrected fixture pose,
   so a large correction can leave the *start* of the approach path is still keyed to the old
   fixture geometry. In practice this is lower risk than the lift side because the approach
   prefix is typically planned from a fixed hover/transit region well clear of the fixture, but
   the same transform-and-blend treatment should be considered for symmetry (see Subtask 6
   below) — flagged as a stretch item, not blocking the lift fix.
4. **`MAX_TRANSLATION_M` / `MAX_YAW_RAD` are already 0.15 m / 30°** (module-level constants,
   `patch_motion_for_fixture_correction.py:84-85`), not merely mentioned in prose — so "large
   fixture corrections up to the configured bounds" in the Benefits section is a concrete,
   already-enforced ceiling, and the requirements/testing doc below tests at a much smaller,
   realistic 10 mm / 30° envelope (see companion requirements-and-testing file).
5. **No `arm_chain.active_to_full` mismatch**: the plan's pseudocode for
   `transform_lift_trajectory` matches the FK/IK calling convention already used elsewhere in
   the file (`_resolve_pose_near_reference`, `_solve_vertical_descent`) — `active_to_full` /
   `active_from_full` round-trips and `arm_chain.forward_kinematics` taking the full-q vector.
   Good: the new helper can be written as a straightforward sibling of
   `_resolve_pose_near_reference` rather than inventing new conventions.

**Conclusion:** the plan's problem statement and proposed fix are sound and match the
codebase as of this date. The subtasks below turn it into an ordered, reviewable change.

---

## Problem: Current Implementation

### Current Code
```python
# planning/patch_motion_for_fixture_correction.py:795-805
lift_idx = int(record['lift_motion_index'])
original_lift = np.asarray(paths[lift_idx][2], dtype=float)
lift_hover_i = int(record['lift_hover_waypoint_index'])

departure = blend_path_from_start(
    original_lift[lift_hover_i:], corrected_hover_active)
lift_active = descent_active[::-1].copy()
corrected_lift = np.vstack([lift_active, departure[1:]])
close_ratio = float(paths[int(record['close_motion_index'])][2])
_check_collision(
    motion_planner, corrected_lift, close_ratio,
    part_id=part_id, motion_type=motion_type, label='corrected lift/departure')
```

### The Issue

1. **Assumption:** Old lift waypoints remain collision-free at new fixture pose
2. **Reality:** If fixture moved significantly, old lift trajectory intersects new fixture position
3. **Result:** Collision check fails (`_check_collision` raises `RuntimeError('... corrected lift/departure collision ...')`), patch aborts for that pickup
4. **Impact:** Can't correct large fixture displacements (> ~5cm)

### Why It Happens

- Old lift was planned to move away from the fixture at its **nominal pose**
- At the **new pose**, the path likely goes through the fixture
- `blend_path_from_start` is a joint-space lerp with a decaying weight — by construction it
  reverts to the **exact original, untransformed** waypoint by the end of the segment, so the
  tail of the lift (the part furthest from the corrected grasp, closest to going back through
  where the fixture now sits) gets essentially none of the correction

---

## Solution: Fixture-Relative Transform + Blend

### Key Insight

The lift motion is entirely relative to the fixture. We can:
1. Apply the fixture correction (SE(2) transform) to every lift waypoint
2. Then blend the end back to where the original plan continues

This is **cheap** because:
- We're not re-solving from scratch
- We reuse the original continuation motion
- We only add two small IK operations: transform + blend

### Algorithm

#### Step 1: Transform Lift Trajectory

Each waypoint in the old lift gets transformed by the fixture correction:

```python
def transform_lift_trajectory(lift_waypoints, arm_chain, dx_cm, dy_cm, dyaw):
    """Apply fixture SE(2) correction to lift waypoints via IK."""
    
    transformed = []
    for q_active in lift_waypoints:
        # Forward kinematics: get current Cartesian pose
        q_full = arm_chain.active_to_full(q_active)
        pose_old = arm_chain.forward_kinematics(q_full)
        
        # Apply SE(2) correction (same as applied to grasp pose)
        pos_old = pose_old[:3, 3]
        x, y, z = pos_old
        c, s = np.cos(dyaw), np.sin(dyaw)
        x_new = c*x - s*y + dx_cm
        y_new = s*x + c*y + dy_cm
        z_new = z  # SE(2) = only planar translation + yaw
        
        # Apply yaw rotation to orientation
        R_old = pose_old[:3, :3]
        Rz = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        R_new = Rz @ R_old
        
        # Solve IK for transformed pose (seeded from original config)
        pose_new = eye(4)
        pose_new[:3, :3] = R_new
        pose_new[:3, 3] = [x_new, y_new, z_new]
        
        q_full_new, _ = inverse_kinematic_optimization(
            arm_chain, pose_new,
            starting_nodes_angles=q_full,  # Same branch
            orientation_mode='all',
            optimizer='least_squares',
            regularization_parameter=1.0)
        
        q_active_new = arm_chain.active_from_full(q_full_new)
        transformed.append(q_active_new)
    
    return array(transformed)
```

**Cost:** N IK solves (where N = number of lift waypoints, typically ~5-10)

#### Step 2: Find Continuation Point

```python
# The original motion plan continues after the lift
# Find where it starts
continuation_idx = next(
    i for i in range(lift_idx + 1, len(paths))
    if paths[i][1] == 'arm'  # First arm motion after lift
)

# Get its starting config
continuation_q = paths[continuation_idx][2][0]
continuation_pose = arm_chain.forward_kinematics(continuation_q)
```

This point is guaranteed collision-free (it's part of the original plan without fixture consideration).

#### Step 3: Blend to Continuation

```python
def plan_cartesian_blend(arm_chain, start_pose, end_pose, start_q, n_steps=5):
    """Linear Cartesian path with IK solving."""
    
    blend_configs = [start_q]
    
    for alpha in linspace(0.1, 1.0, n_steps - 1):
        # Linear position interpolation
        pos = (1-alpha)*start_pose[:3,3] + alpha*end_pose[:3,3]
        
        # SLERP orientation
        R_start = Rotation.from_matrix(start_pose[:3, :3])
        R_end = Rotation.from_matrix(end_pose[:3, :3])
        slerp = Slerp([0, 1], Rotation.concatenate([R_start, R_end]))
        R = slerp([alpha]).as_matrix()[0]
        
        # Solve IK at this intermediate point
        pose = eye(4)
        pose[:3, :3] = R
        pose[:3, 3] = pos
        
        q, _ = inverse_kinematic_optimization(
            arm_chain, pose,
            starting_nodes_angles=blend_configs[-1],  # Continuous branch
            optimizer='least_squares',
            regularization_parameter=1.0)
        
        blend_configs.append(arm_chain.active_from_full(q))
    
    return array(blend_configs)

transformed_lift_end_q = transformed_lift[-1]
transformed_lift_end_pose = arm_chain.forward_kinematics(transformed_lift_end_q)

blend = plan_cartesian_blend(
    arm_chain,
    transformed_lift_end_pose,
    continuation_pose,
    transformed_lift_end_q,
    n_steps=5
)
```

**Cost:** 5 IK solves (n_steps=5, typically)

#### Step 4: Assemble and Replace

```python
# Assemble the full corrected lift
lift_active = descent_active[::-1]  # Grasp → hover (reversed descent)

corrected_lift = vstack([
    lift_active,                    # 1..2 waypoints
    transformed_lift[1:],           # Skip first (duplicate of lift_active[-1])
    blend[1:]                       # Skip first (duplicate of transformed_lift[-1])
])

# Collision check
_check_collision(motion_planner, corrected_lift, close_ratio)

# Replace in motion.pkl
paths[lift_idx][2] = corrected_lift.tolist()
```

---

## Cost Analysis

| Operation | Cost | Why |
|-----------|------|-----|
| Transform lift | N IK solves | N ≈ 5-10 waypoints |
| Blend to continuation | 5 IK solves | Fixed n_steps=5 |
| **Total** | **N + 5** | ~10-15 IK solves |
| Current approach | ~1 collision check | Reuse waypoints |
| **vs. Re-solve lift** | **50+ IK solves** | Entire trajectory from scratch |

**Verdict:** More expensive than current (which is cheap but breaks), much cheaper than re-solving.

---

## Benefits

1. **Collision-safe:** Transformed lift avoids fixture at new pose by construction
2. **Robust:** Works for fixture corrections up to the configured bounds (~15cm / 30°)
3. **Reuses original motion:** The continuation (transport) is unchanged
4. **Modest cost:** Only ~15 IK operations added
5. **Continuous:** Lift→blend→continuation is smooth at all seams

---

## Implementation Changes

### Files to Modify
- `planning/patch_motion_for_fixture_correction.py` (the `corrected_lift` block, currently
  `patch_motion_for_fixture_correction.py:795-805`)
- `planning/utils/fixture_correction_paths.py` (new pure-math helpers, alongside the existing
  `corrected_hover_pose` / `vertical_pose_path` / `retarget_path_endpoint` / `blend_path_from_start`)

### Imports to Add
`Rotation`/`Slerp` are already imported at module level
(`patch_motion_for_fixture_correction.py:62`); no new imports needed there. `numpy` is already
imported everywhere touched.

---

## Implementation Subtasks

Ordered so each subtask is independently reviewable and testable before the next depends on it.
Numbers reference the companion requirements/testing doc's requirement IDs (`R1`, `R2`, ...).

### Subtask 1 — `transform_lift_trajectory` (pure-math + IK helper)
- Add to `planning/utils/fixture_correction_paths.py` (SE(2) math) plus a thin IK-driving
  wrapper in `patch_motion_for_fixture_correction.py` (it needs `arm_chain` /
  `inverse_kinematic_optimization`, which the utils module doesn't currently depend on — keep
  the dependency boundary the same as today: utils stays pure numpy, the patcher owns IK calls).
- Split into:
  - `board_delta_pose_transform(dx_cm, dy_cm, dyaw)` → pure 4x4 SE(2)-in-3D matrix, in
    `fixture_correction_paths.py`, unit-testable without any IK/chain dependency.
  - `_transform_lift_trajectory(arm_chain, lift_active, dx_cm, dyaw_delta, seed_full)` in the
    patcher: FK each waypoint, apply the transform, IK back on the same branch (mirrors
    `_resolve_pose_near_reference`'s seeding-on-previous-solution pattern already used for
    `_solve_vertical_descent`), raise the existing FK-tolerance `RuntimeError` shape on failure.
- **Requirement:** R1 (transform correctness), R4 (IK branch continuity).

### Subtask 2 — `_find_continuation_arm_motion` / continuation pose lookup
- Small, already well-specified by the plan's pseudocode. Implement as a helper next to
  `_find_preceding` (same file, same style: raises `LookupError` with a clear message rather
  than returning `None`, consistent with every other `_find_*` helper in this module).
- **Requirement:** R2.

### Subtask 3 — `plan_cartesian_blend`
- Reuse the existing DLS/Slerp machinery already written for `_continuation_candidate`
  (`patch_motion_for_fixture_correction.py:180-233`) instead of writing a second Cartesian-blend
  implementation from scratch — that function already does "Slerp + step-sized IK + FK
  validation" for exactly this kind of short SE(3) hop. Either factor its body into a reusable
  `_cartesian_ik_path(...)` both call, or call `_continuation_candidate` directly with the lift's
  transformed-end pose and the continuation pose. Prefer the factor-out: it removes duplicate
  Slerp/DLS code rather than adding a third copy.
- **Requirement:** R3, R4.

### Subtask 4 — Assemble `corrected_lift` and replace the current block
- Replace the `departure = blend_path_from_start(...)` / `corrected_lift = np.vstack(...)`
  lines with: transform (Subtask 1) → find continuation (Subtask 2) → blend (Subtask 3) →
  vstack, keeping the existing `_check_collision(..., label='corrected lift/departure')` call
  unchanged immediately after (it already fails closed; no change needed to its contract).
- Update `report_pickups` fields: add `blend_waypoint_count`,
  `lift_transform_waypoint_count`, keep every existing key (backward-compatible report schema
  per the "Backward Compatibility" section below).
- **Requirement:** R5 (report schema), R6 (collision check still gates).

### Subtask 5 — Unit tests
- `test_transform_lift_trajectory` (new, `planning/tests/test_fixture_correction_paths.py` for
  the pure SE(2) math; a small addition to `test_fixture_correction_runtime.py` or a new
  `test_fixture_correction_lift_transform.py` for the IK-driving wrapper using the existing
  `FakeChain`/`FakePlanner` pattern from `test_fixture_correction_runtime.py:11-37`).
- `test_plan_cartesian_blend` / continuity checks: same file, mirroring
  `test_joint_path_join_helpers_have_exact_endpoints`'s exact-endpoint style
  (`test_fixture_correction_paths.py:24-35`).
- **Requirement:** R1-R4, all unit-testable without ROS/robot/simulation.

### Subtask 6 (minor sidenote, downgraded from stretch item — see below) — approach-side prefix
- Mirrors the asymmetry noted in "Verification against current code" point 3: the incoming
  approach's prefix (`incoming_prefix`, built by `retarget_path_endpoint`) also reuses
  original/untransformed waypoints for everything before the hover, ramping the correction in
  only at the very end.
- **On inspection (2026-09-14) this is much lower-risk than the lift side and is not worth
  doing.** Below the hover, the approach is a pure vertical descent by construction:
  `vertical_pose_path` (`fixture_correction_paths.py:19-35`) literally raises `ValueError` if
  the hover and grasp poses don't share the same XY/orientation, so there is no possibility of
  lateral drift "in the middle" of the descent — it's already fully corrected, dead straight,
  end to end, once IK-solved from the corrected hover. The only untransformed region is
  `incoming_prefix` itself, i.e. the transit path *above* the hover, which is typically well
  clear of the fixture. The lift side needed fixing because its far end can sweep back through
  the fixture's new position; the approach side's far end (the transit start) generally can't.
  Leave as a documented sidenote, not a queued task, unless a specific transit path is known to
  pass close to the fixture on the way in.

### Subtask 7 — Simulation-based validation
- Covered end-to-end by the companion requirements-and-testing document
  (`fixture_correction_lift_stitching_requirements_and_testing.md`, same directory). Run after
  Subtask 4 lands; it is the acceptance gate for this change, not a substitute for Subtask 5's
  unit tests.

---

## Implementation status (2026-09-14)

Subtasks 1-5 and 7 are done. Files touched:
- `planning/utils/fixture_correction_paths.py` — added `transform_pose_by_board_delta` (R1).
- `planning/patch_motion_for_fixture_correction.py` — added `_find_continuation_arm_motion`,
  `_transform_lift_remainder`, `_blend_lift_to_continuation`; extended `_continuation_candidate`
  with `return_path=True` (Subtask 3's factor-out, rather than a second Cartesian-blend
  implementation); replaced the `blend_path_from_start`-based `corrected_lift` assembly;
  extended `report_pickups` with `lift_transform_waypoint_count`, `blend_waypoint_count`,
  `blend_step_count`, `continuation_motion_index`, `lift_transform_blend_continuity_rad`.
- `planning/tests/test_fixture_correction_paths.py` — R1 unit tests (new).
- `planning/tests/test_fixture_correction_lift_transform.py` — R2-R4, R6 unit tests (new file,
  19 total unit tests across both files, all green).
- `planning/tests/test_fixture_correction_lift_transform_simulation.py` — Subtask 7, in-process
  end-to-end acceptance test against `plumbers_block_new_3` (new file, 15/15 samples validated).

Subtask 6 (approach-side symmetric transform) remains **not done** — downgraded from stretch
item to a documented sidenote (see its own section above): the approach's descent segment below
the hover is already a pure vertical line by construction (`vertical_pose_path` refuses to run
otherwise), so there's no "adjustment in the middle" for it to need. Not queued as future work.

**Finding from simulation testing** (full detail in the requirements/testing doc's Status
section): the real lift segment for `plumbers_block_new_3` has 445 waypoints, not the ~5-10 the
Cost Analysis table above assumed — still fast in practice (~11s/pickup-correction end to end).
Separately, one real `_transform_lift_remainder` IK failure was found and isolated to a
**positive board-native-x translation combined with positive yaw**, specific to this fixture's
already-documented near-singular `hold`-arm nominal pickup config — not a defect in the
transform/blend logic itself (the same code succeeds for backward-x, forward-y-only, and
yaw-only corrections of the same magnitude). No production-code change was made for this per
user direction; it's recorded as a known characteristic of this fixture/pose rather than encoded
as a general rule, since it would need characterization across more fixtures first.

## Testing Strategy

### Unit Tests
- `test_transform_lift_trajectory`: Verify SE(2) application is correct
- `test_plan_cartesian_blend`: Verify blend produces continuous path
- `test_blend_continuity`: Verify waypoint connection is smooth

### Integration Tests
- Small correction (1cm, 1°): Should match or improve current
- Medium correction (5cm, 10°): Should handle robustly
- Large correction (15cm, 30°): Should not break (current fails)
- Edge case: Correction that would have caused lift collision

### Regression Tests
- Run existing test suite on plumbers_block_new_3 with proposed change
- Verify corrected_motion_sha256 is deterministic
- Verify correction_report.json includes blend waypoint counts

---

## Backward Compatibility

- ✅ Same input (motion.pkl + fixture_pose_correction.json)
- ✅ Same output structure (motion.pkl + correction_report.json)
- ✅ Report augmented with new fields (blend_waypoint_count, etc.)
- ⚠️ Corrected motion will differ (but should be more correct)

---

## Future Enhancements

1. **STOMP polish:** Apply singularity-aware smoothing to transformed lift
2. **Adaptive blend steps:** n_steps based on distance/angle
3. **Alternative blends:** Circular arc in end-effector space instead of linear
4. **Partial transforms:** Only transform the fixture-relative part, keep rigid approach as-is

---

## References

- Current implementation: `planning/patch_motion_for_fixture_correction.py:795-814`
- Grasp correction code: `_resolve_pickup_q_least_motion()` (lines ~329)
- Fixture world frame: `planning/utils/fixture_world_frame.py:world_delta_to_board_delta()`
