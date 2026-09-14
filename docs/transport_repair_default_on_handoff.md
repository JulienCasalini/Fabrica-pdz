# Handoff — transport repair default ON + `switch` goal-IK fix

**Date:** 2026-09-04
**Branch:** `dual-arm-kuka` (uncommitted)
**Scope:** flip transport trajectory repair to default-on, fix a `plan_path_switch`
IK-branch defect found while investigating "senseless motion after the holder
regrasps", make the OpenGL MP4 render 4× slow-motion by default.

Companion docs: `transport_repair_flag_reference.md` (what the flag does + every
parameter), `transport_trajectory_repair_testing_plan.md` (the Tier 0–4
validation routine and its execution log), `stomp_transport_singularity_recovery_quickstart.md`
(the sibling singularity feature).

---

## 1. What changed this session

### 1a. Transport repair is ON by default

`planning/config.py`: `TRANSPORT_REPAIR_ENABLED = False → True`.

- `run_motion_plan[_reliable].py` default `--repair-transport auto` follows the
  config, so **every plan now runs Phases 2–4** (branch reconciliation + inflation
  replan + STOMP inflation mode) on `transport` segments.
- **Opt out per run:** `--repair-transport off`.
- Phase 1 (`TRANSPORT_JS_DISTANCE_BETA`) is unchanged at `0.0` — the metric-blend
  A/B (rollout checkpoint 2) was not run and is independent of this flag.
- `--repair-transport off` + `TRANSPORT_JS_DISTANCE_BETA == 0.0` still reproduces
  the pre-feature planner byte-for-byte (`motion.pkl` / `commands.pkl`).

### 1b. `plan_path_switch` — nearest collision-free IK branch

`planning/robot/motion_plan_arm.py`, `plan_path_switch` `resolve_goal_ik`
fallback (~L1476–1560). **Not** part of `--repair-transport` (which is
transport-only); always on.

- **Before:** when the sequence's goal config (`pickup_q_move` from
  `get_pickup_arm_q`) is in collision, the fallback re-solved the goal pose from
  100 random seeds and took the **first** collision-free hit — no regard for how
  far it is from where the arm actually is.
- **After:** build candidates (q_start + 3 regularized IK from q_start +
  structured ±π single-joint and elbow/wrist-pair flips + 60 random restarts),
  keep only pose-exact collision-free ones, return the **closest to `q_start`**.
  Same ranking `reconcile_ik` (Phase 2) uses.
- Only executes when the naive goal IK collides (rare). No signature change, no
  new deps.

### 1c. OpenGL MP4 renders default to 4× slow-motion

`rendering/render_motion_plan.py`: new `--slowdown` (float, default **4.0**) —
the recorded MP4 framerate is `fps / slowdown` (30 → 7.5). Frame content and
`traj.npy` unchanged; interactive/`--paused` viewer unaffected.
`rendering/run_rendering_opengl.sh`: `--slowdown N` option + `RENDER_SLOWDOWN`
env. `--slowdown 1` = real speed. Blender path (`render_traj_blender.py`) not
touched.

### Files touched (this session only)

| file | change |
|---|---|
| `planning/config.py` | `TRANSPORT_REPAIR_ENABLED` → `True` + comment |
| `planning/robot/motion_plan_arm.py` | `plan_path_switch` nearest-branch fallback |
| `rendering/render_motion_plan.py` | `--slowdown` (default 4) |
| `rendering/run_rendering_opengl.sh` | `--slowdown` / `RENDER_SLOWDOWN` |
| `docs/transport_repair_flag_reference.md` | new (earlier this session) + default-on updates |
| `docs/transport_trajectory_repair_testing_plan.md` | checkpoint-3 note |
| `docs/aruco_pickup_fixture_quickstart.md`, `docs/regen_motion_render_gazebo_quickstart.md` | `--slowdown` docs |
| `REPRODUCE_KUKA_PDZ8.md` | "repair on by default" note |

The branch carries a large amount of *other* uncommitted work (the whole
STOMP/transport-repair feature, hover-park, `RETRACT_CLEARANCE`, ArUco fixtures,
renderer wrappers). `git diff --stat` is not a guide to this session's edits —
the table above is.

---

## 2. Why — evidence

### The "senseless motion after the holder regrasps" (pb)

Probed every `switch` segment in `plumbers_block_new_3`: captured the exact
planning inputs, searched for collision-free IK branches of the *same flange
pose* closer to `q_start` (probe: session scratchpad `switch_probe2.py`).

| switch | d_direct | collision-free branches | closest | verdict |
|---|---|---|---|---|
| hold regrasp reposition (motion entry 30) | 3.01 rad | 65 | 2.97 (0.99×) | already optimal — **not** an IK-branch issue; it's the grasp pose the sequence picked |
| move switch → part-4 pickup (entry 32) | 4.44 rad | — | probe found a ~1.8-rad cluster; live re-run lands 3.72 | **fixable — was taking a random far branch** |
| other 3 switches | 1.7–2.6 rad | 56–61 | ≈ d_direct | already optimal |

So extending full Phase-2 reconciliation to *all* switch segments would spend IK
budget for zero gain on 4 of 5; the one real defect is the `resolve_goal_ik`
fallback picking a random branch. Hence the targeted fix (1b).

### Effect of the switch fix — pb, seed 0, repair on

| motion entry | before | after |
|---|---|---|
| 32 `move/arm switch` → part-4 pickup | d_direct 4.44 rad, ×1.02 | **3.72 rad, ×1.01** (−16 %) |
| 35 `move/arm transport` part 4 (cascade) | d_direct 4.85, jlen 6.63, **×1.37**, 860 samp | **3.68, jlen 4.02, ×1.09**, 481 samp |
| 30 `hold/arm switch` (the regrasp) | 3.01, ×1.15 | 3.01, ×1.15 — unchanged, as predicted |

Everything else byte-stable or trivial nondeterministic drift.
`validation.json`: `success: true`, 4 insertion segments / 952 samples —
unchanged. The exact switch reduction varies run-to-run (upstream wall-clock
nondeterminism changes `q_start`); the fix always picks the nearest valid branch
instead of a random far one.

### Effect of repair default-on

From the Tier 0–4 routine (`transport_trajectory_repair_testing_plan.md`
execution log, 2026-09-03) and this session's regens:

- Tier 4: 26 transport segments, `effective_inflation` `>×1.6` band 3→0, `>×3.0`
  2→0, max ×7.56→×1.24, mean 1.51→1.02. No necessary-travel segment touched.
- `cooling_manifold_aruco_2` (repair on, seed 0): 2 Phase-3 replans accepted
  (seed inflation ×3.56 / ×6.30 → shipped ≈×1.08), `commands.pkl` byte-identical,
  `motion.pkl` −3.6 %, insertion replay 6 seg / 796 samp unchanged.
- `plumbers_block_new_3` (repair on + switch fix): see the table above.
- Every seed 0–4 on both shipped assemblies and both aruco targets solves and
  passes fresh dense validation with repair on.

---

## 3. Verified

- `python -m planning.tests.{test_manipulability,test_stomp,test_recover_transport,test_transport_repair}` — all green after both changes.
- pb + cm aruco plans regenerated, `validation.json success: true`, insertion
  segment/sample counts unchanged vs pre-regen.
- `--repair-transport off` path unchanged (byte-identity invariant is the Tier-1
  gate; verified 2026-09-03, not re-run today — the flag flip does not alter the
  off code path).

## 4. Risks / open items

1. **Committed KUKA plans not regenerated.** `logs/kuka_pdz8_table111x115/*` still
   hold pre-repair trajectories. Rollout checkpoint 5: regenerate them in a
   dedicated commit and re-run `check_kuka_pdz8_reproduction.py --deep`; update
   `REPRODUCE_KUKA_PDZ8.md` sample counts if they move. **Do this before relying
   on the committed plans.**
2. **`cooling_manifold_aruco_2` was regenerated *before* the switch fix** (1b).
   Its switch segments would also get nearest-branch behaviour on a re-run; it
   was not re-run (no cm inflation/branch pathology observed, low priority).
3. **No test covers `plan_path_switch`.** Add one: stub `goal_collision_fn` so
   the naive `q_goal` "collides" and a near + a far collision-free branch exist;
   assert the fallback returns the near one. Put it in
   `planning/tests/test_transport_repair.py` or a new `test_switch_resolve.py`.
4. **Determinism is single-process only** — `smooth_path(max_time=120)` at
   `motion_plan_arm.py:1265` is wall-clock-bounded; concurrent `run_motion_plan.py`
   invocations are not byte-identical. Run the Tier-1/2 byte-identity gates with
   no other planner active. This is unchanged by today's edits.
5. **Scope of the flag flip.** `TRANSPORT_REPAIR_ENABLED` is a plain bool, not
   arm-gated; `--repair-transport auto` now enables repair for any arm type, not
   just the KUKA cell. On this branch only KUKA plans are produced, so this is
   moot — but if panda plans return, gate `do_repair` on `arm_type == 'kuka'` in
   `run_motion_plan.py` (~L131).
6. **Everything is uncommitted.** A plain `git checkout` of the branch already
   carries this; nothing is on `main`.

## 5. Next steps (suggested order)

1. Add the `plan_path_switch` regression test (item 3).
2. Regenerate + revalidate the committed KUKA plans (item 1); commit as
   "plan regeneration: transport repair default-on".
3. Commit the code/doc changes (config flip, switch fix, render slowdown) —
   ideally as three separate commits.
4. (Later) Phase 1 β A/B — rollout checkpoint 2 — if further inflation reduction
   on the necessary-travel band is wanted.

## 6. Revert

- Repair default: set `planning/config.py` `TRANSPORT_REPAIR_ENABLED = False`
  (or just pass `--repair-transport off`).
- Switch fix: revert the `plan_path_switch` hunk in `motion_plan_arm.py`
  (self-contained, ~85 lines, restores the "first random branch" loop).
- Render slowdown: `--slowdown 1`, or revert the two `rendering/` files.
