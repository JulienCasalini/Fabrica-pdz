# KUKA + PDZ Assembly Planning Notes

## Objective

Produce a complete feasible dual-arm Fabrica plan for both `plumbers_block` and
`cooling_manifold`, using the KUKA arms and the full PDZ gripper collision
geometry.

A complete result must include:

- an assembly sequence and holder/inserter assignment for every operation;
- feasible grasps and inverse-kinematics solutions for both arms;
- collision-free arm trajectories for the full sequence; and
- saved artifacts that can be replayed or independently checked offline.

## Fixed constraints

- Do not change either KUKA arm, the PDZ gripper, workcell geometry, part
  geometry, or the final assembled relative configuration.
- The final assembly may be translated and yaw-rotated within the workspace.
- Initial loose-part and fixture placement may be changed.
- Sequence, role assignment, grasp sampling, planner algorithms, and planner
  parameters may be changed.
- Prefer offline validation; do not command hardware unless it becomes both
  necessary and explicitly coordinated.

## Current geometry baseline (updated 2026-08-21)

- `kuka-pdz` and `kuka-pdz-8` select the full 8 mm-pad `pdz` model.
- `kuka-pdz-14` explicitly selects the full 14 mm-pad model.
- Full base/chassis collision geometry is enabled.
- The D405 collision box is included as a separate collision object for the
  full PDZ variants.
- The experimental mechanism-only variants remain available under explicit
  `pdz-mech*` names, but are not used for the target runs.

## Prior evidence to re-check

- `logs/kuka140_batch/plumbers_block` reportedly contains a complete older
  iiwa14 + Robotiq-140 plan. Its sequence was 3->2, 4->3, 1->3, 0->2.
- Numerous KUKA and PDZ experiments already exist under `logs/`; determine
  which stages and geometries they actually used before reusing anything.
- `run_planning_batch.sh` does not yet expose `kuka-pdz`; the single-assembly
  driver does.

## Work log

### 2026-08-20

- Confirmed success criteria and allowed optimization variables with the user.
- Started a fresh baseline audit from the current dirty worktree; existing user
  changes and historical logs must be preserved.
- Historical `pdz-mech-14` runs completed both target assemblies, including
  motion planning, but they are not acceptable final results because they omit
  the chassis/camera/connector collision structure.
- The mechanism-only optimized disassembly chains keep a single held base:
  `plumbers_block`: move 1, 0, 4, 3 while holding 2; `cooling_manifold`: move
  2, 5, 3, 4, 0, 6 while holding 1. (Assembly order is the reverse.)
- Existing full-`pdz` (not `pdz-14`) runs generated per-part grasps and IK but
  failed sequence planning. The terminal missing pair is especially clear:
  `plumbers_block` has zero feasible 4-2 grasp pairs and
  `cooling_manifold` has zero feasible 4-1 pairs. This points to dual-gripper
  interference near the assembled goal, not a basic reachability failure.
- Older KUKA + Robotiq-140 artifacts are complete for both targets and provide
  useful precedence/sequence references, but cannot validate the PDZ geometry.
- The authoritative full-`pdz-14` baseline also fails sequence planning for
  both assemblies. It confirms the same critical pairs: 4-2 for
  `plumbers_block`, 4-1 for `cooling_manifold`.
- Rechecking those cached pairs with all planner dilation removed still yields
  zero feasible pairs. The cooling-manifold contacts are true PDZ-to-PDZ
  intersections, chiefly full base/chassis against the other full base and
  D405 box. Therefore reducing the 10 mm planning buffer is not a valid fix.
- The next permitted lever is grasp diversity: search additional surface-point
  sampling seeds/orientations for the critical move/hold pairs while retaining
  exact full collision geometry.

### 2026-08-21

- Found a grasp-sampling coverage defect specific to the asymmetric full PDZ
  envelope: each antipodal contact pair had only one contact ordering. Sampling
  both orderings exposes the 180-degree wrist-roll alternative without changing
  the gripper or grasp contacts. This produced full-geometry pairs for the
  previously empty plumber 4-2 and cooling 4-1 operations.
- Added `planning/merge_grasp_caches.py` and merged collision-safe grasp caches
  for cooling manifold so one sequence can use coverage found in separate
  sampling runs. IDs are remapped and provenance is retained in the cache.
- Added `planning/run_regrasp_seq_plan.py`. It preserves precedence,
  connectivity, grasp-pair, IK, and collision checks while allowing the holder
  to release/regrasp between operations. The legacy planner's requirement to
  keep one holder grasp across adjacent operations was unnecessarily ruling out
  feasible sequences.
- Fixed the execution order at holder changes: after each insertion the mover
  now releases and parks before the holder changes grasp. The former order
  created real PDZ-to-PDZ collisions with the mover left at the insertion pose.
- Corrected switch jaw ordering. Larger `open_ratio` is wider; switches now
  widen before travel or narrow after travel, and always plan the arm motion at
  the wider of the two states.
- Tightened RRT edge checking to at most 0.01 rad per joint and made every
  interpolated trajectory a hard collision check. If smoothing cuts a corner,
  the preserved raw RRT path is densely checked and used instead.
- Restored fine Cartesian endpoint handling. Pickup/placement and regrasp
  endpoints may be inside the conservative buffer while exact-clear. The
  planner uses 5 mm steps (adaptively subdivided to 0.5 mm near a joint limit),
  then obtains an extra 1 cm of buffered clearance before free-space motion.
- Added narrowly scoped contact semantics:
  - a carried part may contact only ground/the designated fixture support while
    leaving or entering its supported pose;
  - released fingers may contact only the designated regrasp target during the
    fine endpoint approach;
  - neither exception permits arm, neighboring-part, fixture (outside the
    designated support), or dual-arm collisions.
- Added collision-aware alternate IK selection for mover pickup poses. This was
  required for cooling part 0: one KUKA branch collided at links 3-5 while a
  different branch reached the identical gripper pose exactly collision-free.
- Added checked fallback goal-clearance directions. Cooling part 4 cannot move
  farther along its nominal separation vector without colliding with the holder,
  but its tool-back direction is collision-free and does not change the
  insertion path or assembled pose.
- Shifted the complete cooling loose-part fixture rigidly by +5 cm in X. This
  removes an exact link-3/link-4 collision at the first mover pickup. Part poses
  and the fixture mesh were shifted together; the workcell and final assembly
  were not changed. Final fixture bounds are X `[-5, 15]` cm, Y `[25, 55]` cm.

## Prior full-14 feasible plans

Both plans use KUKA + full `pdz-14` geometry, including the PDZ base/chassis,
camera, and connector structure.

### Plumber's block

Forward assembly order and cached grasp IDs:

1. insert part 3 while holding part 2 (`move=706`, `hold=938`);
2. insert part 1 while holding part 3 (`move=1981`, `hold=1623`);
3. insert part 0 while holding part 2 (`move=2156`, `hold=1964`);
4. insert part 4 while holding part 2 (`move=2126`, `hold=1772`).

Artifacts: `logs/kuka_pdz_full_final/plumbers_block`.

- 45 high-level commands, 49 motion segments, 8,489 arm samples.
- Dense exact insertion replay: 4 segments / 952 samples, zero failures.
- Motion planning time for the saved realization: 303.61 s.

### Cooling manifold

Forward assembly order and cached grasp IDs:

1. insert part 2 while holding part 1 (`move=1337`, `hold=103`);
2. insert part 5 while holding part 1 (`move=2259`, `hold=128`);
3. insert part 6 while holding part 1 (`move=1891`, `hold=119`);
4. insert part 0 while holding part 1 (`move=1731`, `hold=103`);
5. insert part 4 while holding part 1 (`move=1712`, `hold=79`);
6. insert part 3 while holding part 1 (`move=2479`, `hold=187`).

Artifacts: `logs/kuka_pdz_full_final/cooling_manifold`.

- 63 high-level commands, 74 motion segments, 12,788 arm samples.
- Dense exact insertion replay: 6 segments / 796 samples, zero failures.
- 51 terminal samples are intentional ground-only contacts on parts 2, 3, 5,
  and 6. Their fixed final meshes have `min_z=0`; each contact set is a
  contiguous suffix ending at the correctly assembled pose.
- Motion planning time for the saved realization: 658.77 s.

## Validation and remaining boundary

- `planning/validate_assembly_motion.py` independently replays every saved
  insertion sample. It checks robot/gripper against all static parts, fixture,
  ground/workcell, and the other arm, plus carried-part collisions against loose
  parts, fixture/ground, and the other arm. Only carried-part contact with the
  growing assembly and the verified terminal ground support described above is
  intentional.
- `validation.json` in each final artifact directory records the passing result.
- This is an offline geometric/kinematic result. It has not yet been executed on
  physical KUKA hardware or validated for dynamics, calibration error, cable
  routing, controller tracking error, or real fixture tolerances. Those require
  a separate guarded hardware commissioning step.

## Updated physical table and 8 mm-pad result (2026-08-21)

### Enforced workcell envelope

- The table ends at the outer left/right faces of the 27 cm steel mounting
  blocks. With the KUKA base centers 84 cm apart, usable width is exactly
  `84 + 27 = 111 cm`.
- The rear edge remains 6 cm behind the mounting blocks. The front free space
  is now 86 cm, so total depth is `6 + 23 + 86 = 115 cm`.
- In planner coordinates the exact table bounds are X `[-55.5, 55.5]` cm and
  Y `[-87.7, 27.3]` cm.
- The final assemblies remain centered at `[0, -15, 0]` cm. Both final
  footprints, every loose-part pickup footprint, and both fixtures are checked
  against the exact table bounds during generation and independent validation.
- Both fixture layouts start at Y `-62.7` cm. The plumber fixture is 25 x 20 x
  4.5 cm with bounds X `[-12.5, 12.5]`, Y `[-62.7, -42.7]`. The cooling fixture
  is 25 x 25 x 4.5 cm with bounds X `[-12.5, 12.5]`, Y `[-62.7, -37.7]`.

The old successful fixtures at positive Y were behind the robots and outside
the physical table. Their insertion grasps were useful as candidates, but none
of their old fixture placements or free-space trajectories were reused.

### 8 mm pad geometry and feasibility margin

- The bare closed finger gap is 28 mm and each finger travels 32 mm. For pad
  thickness `t` per side, closed pad gap is `28 - 2t` mm and the required
  normalized opening for object width `w` is
  `(w - (28 - 2t)) / 64`.
- With 8 mm pads the closed gap is 12 mm. All selected grasps are inside the
  modeled travel range.
- Cooling parts 0 and 4 use 13 mm pinch widths, giving opening ratio `0.015625`
  and only 1 mm total geometric width margin above the closed gap. This is the
  most tolerance-sensitive part of either plan.
- Pads thinner than 7.5 mm cannot geometrically close on a rigid 13 mm feature
  in this model. Therefore the user-permitted 4-7 mm range is not viable for
  the complete cooling plan without a different grasp feature. The preferred
  8 mm pads work, but their actual thickness, compression, parallelism, and the
  calibrated closed stop must be controlled closely.
- The 14 mm grasp cache was used only as a deterministic source of proven
  flange orientations. `retarget_pdz_grasp_cache.py` converts jaw opening,
  seeds the already validated IK branch, and rechecks the full 8 mm gripper,
  insertion/retract poses, workcell, and every dual-arm grasp pair. It rejected
  no selected candidate on jaw width.

### Final table-constrained 8 mm plans

Artifacts are under `logs/kuka_pdz8_table111x115` and use `gripper=pdz`, which
includes the complete base/chassis, connector structure, D405 box, and 8 mm
finger meshes.

Plumber's block forward assembly:

1. insert part 3 while holding part 2 (`move=6`, `hold=938`);
2. insert part 1 while holding part 2 (`move=137`, `hold=938`);
3. insert part 0 while holding part 2 (`move=2331`, `hold=938`);
4. insert part 4 while holding part 2 (`move=2126`, `hold=1772`).

Saved result: 39 commands, 43 motion segments, 6,354 arm samples, and 280.08 s
planning time. Independent dense validation passes 4 insertion segments / 952
samples with zero failures and all parts final.

Cooling-manifold forward assembly:

1. insert part 2 while holding part 1 (`move=1337`, `hold=103`);
2. insert part 6 while holding part 1 (`move=1891`, `hold=187`);
3. insert part 5 while holding part 1 (`move=2259`, `hold=128`);
4. insert part 0 while holding part 1 (`move=1731`, `hold=103`);
5. insert part 4 while holding part 1 (`move=1712`, `hold=79`);
6. insert part 3 while holding part 1 (`move=2479`, `hold=187`).

Saved result: 63 commands, 74 motion segments, 10,024 arm samples, and 604.08 s
planning time. Independent dense validation passes 6 insertion segments / 796
samples with zero failures and all parts final. The 51 terminal ground-contact
samples are intentional contiguous support contacts at the assembled pose.

### Parameters that control success

1. **Fixture location and physical height.** Treating the pickup board as a
   legacy 1 m-tall exclusion wall forced it too far forward and put the first
   held part outside KUKA reach. The conservative pre-generation obstacle is
   now the physical 5 cm-high envelope; final planning uses the exact 4.5 cm
   fixture mesh and every loose part.
2. **Fixture pocket opening sweep.** Pockets must be carved to the actual
   transport jaw state: `max(OPEN_RATIO_REST, grasp + RETRACT_OPEN_RATIO)`.
   The former `grasp + 0.15` assumption made the open 8 mm finger collide with
   the cooling fixture at the first pickup.
3. **Holder IK branch per operation.** Cooling part 6 with holder grasp 119 had
   an exact link-4/link-5 dual-arm collision at the front pickup. The same
   insertion grasp paired with holder grasp 187 is exact-clear. All six pickup
   endpoints are audited against their contemporaneous holder configuration.
4. **Full-PDZ wrist-roll coverage.** Both antipodal contact orderings must be
   sampled because the camera/rear chassis makes the envelope asymmetric.
5. **IK branch preservation and alternatives.** Pad retargeting seeds the known
   source branch; pickup planning may still select another exact collision-free
   branch for the identical flange pose.
6. **RRT edge density and smoothing fallback.** Edges are checked at <=0.01 rad
   joint spacing, execution interpolation is rechecked, and an unsafe smoothed
   shortcut falls back to the preserved raw RRT path. The plumber seed-0 plan
   exercised this fallback reproducibly.
7. **Sampling seed retries.** `run_motion_plan_reliable.py` tries deterministic
   seeds, accepts a result only after dense validation, and restores the prior
   valid artifacts if every attempt fails. `run_kuka_pdz8_targets.sh` is the
   reproducible two-target entry point using the validated retarget caches and
   preferred cooling sequence.

These are still offline geometric/kinematic plans. Hardware commissioning must
add calibration-error margins, cable checks, payload/controller verification,
speed limits, guarded approaches, and stop conditions before execution.

## OpenGL plan renderings

- Added the missing RedMax visualization definition for PDZ variants. The
  `pdz-14` rendering uses the full visual base/chassis and finger meshes plus the
  separately authored D405 collision box, matching the complete envelope used
  by planning.
- `rendering/run_rendering_opengl.sh` now uses an automatically selected Xvfb
  display for headless runs. Optional quick previews can set
  `RENDER_FRAME_STRIDE=N`; the default remains the native replay timing.
- Final H.264 recordings (1024x768, 30 fps):
  - `records/opengl/kuka_pdz_full_final/plumbers_block.mp4` -- 16.63 s,
    499 frames.
  - `records/opengl/kuka_pdz_full_final/cooling_manifold.mp4` -- 25.10 s,
    753 frames.
- Start, midpoint, and final-state PNGs in the adjacent `previews` directory
  were visually checked. Both recordings reach the expected assembled pose and
  show the full PDZ gripper without missing or detached components.
- Added native paused-start support to the RedMax viewer and exposed it through
  `rendering/run_rendering_opengl.sh ... --paused`. Paused mode is interactive,
  loops after playback starts, and stays open until the viewer is closed.
  Controls are Space for play/pause, left-drag to orbit, Shift+left-drag to pan,
  mouse wheel to zoom, `S`/`F` to slow down/speed up, and `V` to print the
  current camera coordinates.
