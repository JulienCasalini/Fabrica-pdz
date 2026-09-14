# Transport IK continuity + recovery aggressiveness — implementation plan

Status: **not started** (design only). Written 2026-09-03 on branch
`dual-arm-kuka`, from the investigation in session
`session_01J9GJ3Epy914Zq9cZFW87Dx`. Supersedes the reverted "seed
`get_pickup_arm_q` from the grasp config" experiment (see Appendix A).

Related: [`stomp_transport_optimization_plan.md`](stomp_transport_optimization_plan.md),
[`stomp_transport_singularity_recovery.md`](stomp_transport_singularity_recovery.md).

---

## 1. Problem statement

Some free-space **transport** segments produce very long joint / workspace
paths between end-effector poses that are close in Cartesian space.

Observed (`logs/kuka_pdz8_cm_aruco/plumbers_block_new_3`, seed 0):

| segment | workspace len | joint len | chord (‖q_goal−q_start‖) | min inv-condition |
|---|---|---|---|---|
| cmd 31 = `move` / part 4, pickup→insertion transport | **107 cm** | 6.5 rad | 4.85 rad | 5.4e-4 |
| every other transport | 7–48 cm | 0.8–4 rad | ratio ≈ 1.1 | > 0.07 |

`dq` for cmd 31 between its two fixed endpoints:
`[-0.07, -0.09, -3.03, -2.53, -0.55, +2.61, -0.90]` rad — joints A3, A4, A6 each
flip ~2.5–3 rad. A4 (elbow, limit ±2.08) cannot wrap, so this is a genuine
**S-R-S redundancy-branch flip** (elbow-up ↔ elbow-down), not a 2π unwrap.

### 1.1 Root cause

A transport's two endpoints are solved by **independent IK calls for different
poses**:

- `q_start` = `pickup_q_move` — numerical IK of the pickup-hover pose at plan
  build time (`run_motion_plan.py::get_pickup_arm_q`), seeded from the rest /
  park pose.
- `q_goal` = `grasps_move[-1].arm_q` — precomputed in `grasps.pkl`, not solved
  at plan time.

Nothing couples the two calls to a common redundancy parameter (arm angle ψ).
When they land in different branches, the joint-space RRT between them must
traverse the full reconfiguration.

### 1.2 Why the current stack does not fix it

- **IK solver** (`planning/robot/ik/`): `N_IK_RESTART = 20` noisy restart loop
  (`add_noise_to_joint_angles`, `noise_level=0.1`, re-seeds from the
  *accumulating* noisy seed) drifts the effective seed several tenths of a rad
  and washes out `q_init`. The adaptive nullspace regularization term
  (`regularization_parameter`) is scaled by the pose-error magnitude, so its
  pull → 0 as the pose is reached. No redundancy resolution; no branch identity
  carried along the plan. `check_success` tol = `1e-4` pos / `1e-6` ori.
- **`recover_transport_path`** (STOMP recovery): may never move the segment
  endpoints, so it cannot re-pair the branches. STOMP is a *local polish*; on
  the cmd-31 seed it thrashes — cost history `108 → 3.6e5 → …`, `best_cost ==
  seed_cost`, because the smoothness update drives the contorted mid-path
  through collision-dense space. The stage-1 singularity-aware RRT re-plan
  (2 attempts) also failed to find a better homotopy.
- **Upstream `yunshengtian/Fabrica`**: identical IK core; *less* mitigation
  (no STOMP recovery at all; `plan_path_retract` IK is unregularized there,
  so it can itself flip the elbow mid-retract).

### 1.3 What was already tried and reverted

Seeding `get_pickup_arm_q` from `grasps_move[-1].arm_q` (with `prefer_close_to`
+ fallback). Measured effect: pickup configs moved **< 0.2 rad** (parts 1–6 on
`cooling_manifold` moved 0.000) — washed out by the 20-restart loop.
Plan-to-plan differences were dominated by RRT non-determinism (a sub-radian
start-config nudge reshuffles RRT-Connect). Net: `cooling_manifold` got a lucky
draw, `plumbers_block` regressed (part 3 transport 18 → 60 cm). Reverted; the
reverted-code re-run reproduced the baseline plan bit-for-bit. See Appendix A.

---

## 2. Goal

Keep transport segments between Cartesian-close poses on a **common IK branch**
so joint travel ≈ chord, **without** changing any task pose and **without**
introducing collisions. Keep STOMP / RRT recovery as a reliable fallback for
the residual "no common collision-free branch" cases, and stop it churning the
plan on cosmetic wins.

Acceptance target for the regression sweep:

- `plumbers_block` cmd 31 `seed_len_ws` 107 → **< 25 cm**, `gate_tripped`
  False (or recovered with a real gain, per Workstream D).
- No transport with joint-len / chord ratio > ~1.5 unless genuinely
  obstacle-forced.
- `validation.json` `success: true`, `insertion_samples` unchanged.
- Non-flagged segments bit-identical vs the current baseline (determinism).

---

## 3. Workstream A — greedy local redundancy resolution  [primary]

A generalized, continuity-driven version of the existing
`plan_path_switch(resolve_goal_ik=True)` branch
(`planning/robot/motion_plan_arm.py:1136-1175`), which today only fires when
`q_goal` is already in collision and takes the *first* collision-free branch.

### A1. Resolution routine

New helper on `ArmMotionPlanner` (or inline in the `resolve_goal_ik` block):

```
resolve_config_for_continuity(goal_pose, continuity_ref, collision_fn, orig_q):
    # collision_fn: bound to THIS phase's scene (gripper state, held part,
    # other-arm pose, placed parts, fixture) — reuse what plan_path_switch
    # already builds as goal_collision_fn.

    seeds  = [ continuity_ref ]
    seeds += [ continuity_ref + delta            # small arm-angle proxies:
               for delta in CONTINUITY_ELBOW_OFFSETS ]   # ± on A3 / A4 / A6
    seeds += [ sample_joint_angles()             # existing collision-escape
               for _ in range(CONTINUITY_RANDOM_SEEDS) ] # fallback

    best, best_d = orig_q, dist_active(orig_q, continuity_ref)
    for s in seeds:
        q = inverse_kinematics(goal_pose[:3,3], goal_pose[:3,:3],
                               q_init=s, n_restart=1, optimizer='least_squares',
                               regularization_parameter=CONTINUITY_REG_PARAM)
        if q is None:                                    continue   # missed tol
        qa = active_from_full(q)
        if collision_fn(qa, buffered=False):            continue
        d = norm(qa - active_from_full(continuity_ref))
        if d < best_d:  best, best_d = q, d
        if best_d < CONTINUITY_TAU:  break                          # good enough
    return best
```

Key points:

- `n_restart=1` + **no** noise + `least_squares` from a seed near the
  self-motion manifold ⇒ least-squares converges to the pose-exact config
  *closest to the seed* — i.e. it projects the seed onto the redundancy
  manifold. This is a numerical 1-DOF arm-angle resolve without a closed-form
  S-R-S IK. (`plan_path_switch` already uses exactly this call shape.)
- `CONTINUITY_REG_PARAM ≈ 3.0` (vs the codebase's 1.0): stronger pull toward
  the seed wins harder against a marginally better pose fit; the seed *is* the
  target here.
- `best` initialised to `orig_q` ⇒ **never worse than today**.
- Cost: ≤ ~15 one-shot IK solves + collision checks per resolved anchor,
  a few ms.

### A2. Wire-up

- `run_motion_plan.py`, the `move` switch command (~line 421): pass
  `continuity_ref = grasps_move[-1].arm_q` alongside the existing
  `resolve_goal_ik = (motion_type == 'move')`.
- `plan_path_switch`: when `continuity_ref is not None`, run A1 **always**
  (not only when `q_goal` is in collision); assign the winner to `q_goal`
  before `self.plan_path(...)`. The existing `return_goal=True` path already
  writes the resolved `q_goal` back into `commands[cid][2]`, so
  `current_states` and the following transport pick it up with no extra
  plumbing.
- **Freeze** `grasps_move[0].arm_q` (feeds the straight-line joint-space
  insertion `plan_path_straight`) and `grasps_move[-1].arm_q` (grasp-DB, pairs
  with `[0]` to define insertion). Only `pickup_q` moves.
- Optional later extension: the hold-arm first pickup (a `transport` task via
  `plan_path`, not `plan_path_switch`) with
  `continuity_ref = grasp_hold.arm_q`. Not a current problem case.

### A3. After resolution

- The transport is replanned as before; endpoints now ~0.3 rad apart ⇒ short.
- Optional: try `direct_path` / a dense straight-line collision check first and
  skip RRT when it passes.
- **No insertion re-validation needed** — `pickup_q` does not feed
  `plan_path_straight`; the dense insertion replay is unaffected.
- Re-validate the **preceding switch** segment (its goal moved).

### A4. Failure handling

No collision-free candidate closer than `orig_q` ⇒ keep `orig_q` (today's
behavior) and let Workstreams C/D handle the long segment. That is the genuine
"no common collision-free branch" case; escalate to a constrained in-place
reconfiguration (CBiRRT / TSR, see §6) or an upstream grasp / pickup-pose
change — out of scope for v1.

### A5. Determinism

The random-seed fallback consumes the global NumPy RNG exactly like today's
`for _ in range(100)` loop, so seed-0 runs stay reproducible. Guard: only draw
random seeds after the deterministic seed ladder fails, and cap the count.

---

## 4. Workstream B — STOMP polish, made reliable  [secondary; after A]

`planning/path/stomp.py`, `_make_stomp_cost_state_fn`, `config.py`.

STOMP's own docstring: *"a local optimizer, not an escape mechanism."* On a bad
seed, "more noise / more iterations" makes it worse (each iter is
`N_ROLLOUTS × N_TIMESTEPS × 2` collision checks — it is collision-check-bound,
~8–9 iters in 13 s). Do these in order:

- **B1. Dual seed.** In `recover_transport_path`, also run STOMP from
  `linspace(q_start, q_goal, STOMP_N_TIMESTEPS)` and keep the better result.
  Post-A that line is short and near-collision-free — gives STOMP a good
  homotopy to *polish* instead of one to *escape*. Biggest lever.
- **B2. Noise annealing.** `stddev_it = stddev * STOMP_NOISE_DECAY ** (it-1)`
  (`≈ 0.92`), or scale by `sqrt(cur_cost / seed_cost)`. Kills late-iteration
  thrashing.
- **B3. Per-joint noise scaled to the segment + limit margin.**
  `stddev[j] = clip(STOMP_NOISE_SCALE * |q_goal[j] - q_start[j]|, 0.02, 0.30)`,
  then `stddev[j] *= min(1, margin_j / (3*stddev[j]))`. The current scalar
  `STOMP_NOISE_STDDEV = 0.08` is too small for joints that must swing ~3 rad
  and too large for joints near a limit (`R_inv` amplifies interior noise on
  top).
- **B4. Robust rollout weighting.** Clip per-state cost at
  `2 * STOMP_C_COLLISION` before the softmax (a collision is a collision;
  36 vs 1 colliding states should not swing the gradient direction), or drop
  the worst rollout per column.
- **B5. Singularity-hinge linear tail.** Current
  `STOMP_W_SINGULARITY * max(0, SIGMA_TARGET - s)**2` has a vanishing gradient
  as `s → 0`. Add `+ STOMP_W_SING_LIN * max(0, SIGMA_TARGET - s)` for a
  constant push out of deep singularities; bump `STOMP_W_SINGULARITY`
  50 → 150.
- **B6. Only after B1–B5:** `STOMP_N_ROLLOUTS` 16 → 32, `STOMP_N_ITERATIONS`
  40 → 80, `STOMP_SEGMENT_MAX_SECONDS` 45 → 90 (split the budget with the
  re-plan stage).

---

## 5. Workstream C — RRT re-plan stage, made aggressive  [secondary]

`recover_transport_path` stage 1 (`motion_plan_arm.py:739-788`) — this is the
actual escape mechanism (homotopy change); STOMP only polishes its output.

- **C1.** `STOMP_REPLAN_SEEDS` 2 → 5.
- **C2.** per-attempt time cap `max(min(0.45*remaining, 20), 1)` →
  `max(min(0.6*remaining, 40), 1)`.
- **C3.** more `smooth_path` time.
- **C4.** feed it the A-resolved endpoints.

---

## 6. Workstream D — tighten acceptance  [do with B/C]

`recover_transport_path` stage 3 (`motion_plan_arm.py:812-851`). Current gate
accepts any candidate beating the seed on `sigma_min` and
`≤ seed_len_ws * (1 + STOMP_LEN_TOL)` — that is how the cosmetic 107→106 change
overwrote `pre_stomp_backup` in the last run.

Replace with: accept a candidate iff it is collision-free at validate density
**and** (`cand_len_ws ≤ 0.9 * seed_len_ws` **or**
`cand_min_sigma ≥ 2 * seed_min_sigma`); otherwise keep the seed **verbatim**
(no backup overwrite, no `traj`/handoff invalidation).

---

## 7. Config additions (`planning/config.py`, STOMP_* block)

| name | value | used by |
|---|---|---|
| `CONTINUITY_REG_PARAM` | `3.0` | A1 |
| `CONTINUITY_TAU` | `0.4` rad | A1 early-exit |
| `CONTINUITY_ELBOW_OFFSETS` | `[±0.15, ±0.35, ±0.7]` on A3/A4/A6 | A1 seed ladder |
| `CONTINUITY_RANDOM_SEEDS` | `8` | A1 fallback |
| `STOMP_NOISE_DECAY` | `0.92` | B2 |
| `STOMP_NOISE_SCALE` | `0.15` | B3 |
| `STOMP_W_SING_LIN` | tbd (start `10.0`) | B5 |

Bumps to existing values: `STOMP_W_SINGULARITY` 50 → 150 (B5),
`STOMP_REPLAN_SEEDS` 2 → 5 (C1), `STOMP_N_ROLLOUTS` 16 → 32,
`STOMP_N_ITERATIONS` 40 → 80, `STOMP_SEGMENT_MAX_SECONDS` 45 → 90 (B6).

---

## 8. Validation plan

- **Unit** (`planning/tests/`): resolution routine on synthetic pose pairs —
  same-branch pair ⇒ picks a config within `CONTINUITY_TAU` of the ref;
  opposite-branch-blocked pair ⇒ returns `orig_q` unchanged.
- **Integration**: re-run `plumbers_block` seed 0 and `cooling_manifold`
  seed 0 with `run_motion_plan_reliable.py --optimized --seeds 0,1,2,3,4
  --optimize-singularity on` (per
  [`regen_motion_render_gazebo_quickstart.md`](regen_motion_render_gazebo_quickstart.md)).
  Assert the §2 targets. Diff transport endpoints and non-flagged segments
  against the current baseline (bit-identical expected off the resolved
  anchors).
- **Regression sweep**: both assemblies × seeds 0–4, dense validation, per the
  `stomp_transport_singularity_recovery` memory-note workflow. Run to a
  scratch copy first; leave `logs/` untouched until green.
- Keep `pre_stomp_backup/` and a pre-change plan snapshot for the A/B diff.

---

## 9. Risks / open questions

- **A1 regularization 3.0 vs pose accuracy** — verify `check_success`
  (`1e-4` / `1e-6`) still passes from the ladder seeds; may need an `n_restart
  = 2–3` fallback for hard poses.
- **Moving `pickup_q`** shifts the preceding switch path and its retract —
  re-validate that segment (A3).
- **Grasp pair itself branch-split** — if `grasps_move[0].arm_q` and
  `grasps_move[-1].arm_q` are on different branches, resolving `pickup_q` to
  `[-1]` still leaves an assembly-entry reconfiguration. v1: detect and
  **flag** (`skip_reason = "grasp_pair_branch_split"`), do not fix.
- **Elbow-offset seeds are a proxy** for the true S-R-S arm angle. If the
  ladder misses feasible ψ intervals, implement closed-form S-R-S IK
  (Shimizu et al. 2008) and enumerate ψ exactly.
- **B6 scale-up** needs the time budget or it will not complete more
  iterations (collision-check-bound).
- **Determinism** — any new global-RNG draw in A1 must sit strictly after the
  deterministic ladder and be counted, or seed-0 reproducibility breaks.

---

## 10. Sequencing

1. **A** (A1–A5) — highest leverage, low risk, self-contained. Land + sweep.
2. **D** — cheap; prevents churn; land alongside A testing.
3. **C** — small; complements A for residual cases.
4. **B** — larger; only meaningful once A + C cut the flagged-segment
   caseload. B1 first, measure, then B2–B5, then B6.

---

## Appendix A — the reverted experiment (2026-09-03)

Change: `get_pickup_arm_q` gained `arm_q_init_fallback` + `prefer_close_to`;
move/hold pickup IK seeded from `grasps_move[-1].arm_q` / `grasp_hold.arm_q`.
Both plans regenerated (seed 0, pass dense validation). Findings:

- pickup configs moved < 0.2 rad (mostly 0.000) — the 20-restart IK loop
  washes out the seed.
- `cooling_manifold`: 3 big detours shrank (ratio 3.6/5.2/6.4 → 1.24/1.24/3.33)
  — attributable to RRT non-determinism (a chaotic response to the sub-radian
  start-config nudge), not the seed.
- `plumbers_block`: cmd 10 (part 3) regressed 18 → 60 cm; cmd 31 workspace
  107 → 79 cm but min inv-condition 5.4e-4 → 2.5e-5 (worse).

Reverted via `git apply -R`. Reverted-code re-run of `plumbers_block` seed 0
reproduced the original plan exactly (cmd 10 back to 18 cm / not-near-singular,
cmd 31 back to 107→106 STOMP-recovered). Conclusion: seed alone is insufficient;
need `n_restart=1` + continuity ranking + per-phase collision (Workstream A).

## Appendix B — literature

- **Arm-angle / SEW parameterization + closed-form IK with joint limits** —
  Shimizu, Kakuya, Yoon, Kitagaki, Kosuge, "Analytical Inverse Kinematic
  Computation for 7-DOF Redundant Manipulators With Joint Limits and Its
  Application to Redundancy Resolution", IEEE T-RO 2008; Elias & Wen,
  "Redundancy parameterization and inverse kinematics of 7-DOF revolute
  manipulators", arXiv:2307.13122 / Mech. Mach. Theory 2024.
- **Global redundancy resolution as DP / shortest path over discretized arm
  angle along a waypoint sequence** — Ferrentino & Chiacchio, "Globally
  Optimal Redundancy Resolution with Dynamic Programming for Robot Planning:
  A ROS Implementation", Robotics (MDPI) 10(1):42, 2021;
  "Dynamic Programming-Based Redundancy Resolution … Considering Breakpoints",
  arXiv:2411.17034, 2024 (+ companion arXiv:2411.17052).
- **Pose-constrained (task-null-space) planning — the "reconfigure in place"
  fallback** — Berenson, Srinivasa, Kuffner, "Task Space Regions: A Framework
  for Pose-Constrained Manipulation Planning", IJRR 2011; Stilman, "Global
  Manipulation Planning in Robot Joint Space With Task Constraints",
  IEEE T-RO 2010.
- **Pose-constrained trajectory optimization** — Schulman et al., "Motion
  planning with sequential convex optimization and convex collision checking"
  (TrajOpt), IJRR 2014.
- **Sequence-consistent config selection (TAMP)** — Hauser & Ng-Thow-Hing,
  "Randomized multi-modal motion planning", IJRR 2011; Toussaint,
  Logic-Geometric Programming; Garrett et al., PDDLStream.
- **Industrial analogue** — KUKA "Status/Turn" bits, ABB `confdata`: pin the
  IK branch along a taught path. The software version is to carry branch
  identity through the plan (what the DP does).
