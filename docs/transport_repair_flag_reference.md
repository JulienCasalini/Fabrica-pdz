# `--repair-transport` — reference

What the flag does, when it fires, and every parameter that governs it.
Companion to `docs/transport_trajectory_repair_testing_plan.md` (validation) and
`docs/stomp_transport_singularity_recovery_quickstart.md` (the sibling
singularity feature).

## TL;DR

- **Transport repair is ON by default** (`config.TRANSPORT_REPAIR_ENABLED = True`,
  since 2026-09-04). Pass **`--repair-transport off`** to get the pre-repair
  planner back.
- With `--repair-transport off` **and** `TRANSPORT_JS_DISTANCE_BETA == 0.0`,
  `motion.pkl` / `commands.pkl` are byte-identical to the pre-feature code.
- It only ever touches **`transport`** segments (free-space pickup → assembly
  moves). `switch`, `assembly`, `init/open/close` are never affected.
- It never moves a segment's Cartesian endpoints. Phase 2 may re-pick the *IK
  branch* used to reach the goal pose; Phases 3–4 only re-route between the fixed
  endpoints.
- Every random draw is on a private per-segment generator seeded from
  `(seed, command_index)` inside `_global_rng_frozen(...)`, so a segment that
  *considers* a repair but does not apply one leaves all downstream RNG
  byte-identical to the off run.

## Controlling it

```bash
# default: repair ON, nothing to pass
python planning/run_motion_plan.py \
  --assembly-dir assets/fabrica/cooling_manifold \
  --log-dir logs/kuka_pdz8_table111x115/cooling_manifold \
  --optimized --seed 0

# disable for one run (pre-repair planner)
python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/cooling_manifold \
  --log-dir logs/kuka_pdz8_table111x115/cooling_manifold \
  --optimized --seeds 0,1,2,3,4 --repair-transport off
```

`--repair-transport {auto,on,off}`, default `auto`:

| value | effect |
|-------|--------|
| `auto` | follow `config.TRANSPORT_REPAIR_ENABLED` (now `True` → phases 2–4 **on**) |
| `on`   | force phases 2–4 on |
| `off`  | force phases 2–4 off |

**Phase 1 is not controlled by this flag.** The joint-space metric blend is
governed only by `config.TRANSPORT_JS_DISTANCE_BETA` and is active on every
transport segment whenever `TRANSPORT_JS_DISTANCE_BETA > 0`, flag or no flag.
`0.0` (the default) is today's pure workspace metric.

## The problem it addresses

Some KUKA transport segments have Cartesian start/goal poses that are close, yet
the planned joint path is very long — RRT-Connect plus the workspace-metric
smoother happily wind up A6/A7 or flip an elbow because the tool pose barely
moves. "Inflation" = `seed_len_js / d_direct` (planned joint-space path length ÷
straight-line joint distance between the endpoints). Values of ×3–×7 were seen on
`cooling_manifold`; a healthy necessary-travel segment sits around ×1.05–×1.25.

## What runs when the flag is on

Ordered; each phase only fires if the previous one left residual inflation.

### Phase 1 — joint-space metric blend  *(flag-independent; `BETA` only)*

Blends a weighted joint-space term into the transport `distance_fn` so the
planner and smoother stop treating gratuitous wrist windup as "near". Weighted by
`TRANSPORT_JS_DISTANCE_WEIGHTS` (A7 down-weighted so *required* wrist travel is
not over-penalised), scaled to workspace units by
`TRANSPORT_JS_DISTANCE_SCALE_CM_PER_RAD`. `BETA = 0` → identical to the old
metric, and the blend wrapper is skipped entirely (zero randomness, zero cost).
Code: `motion_plan_arm.py` `get_fns(..., transport_js_blend=…)` /
`_transport_distance_fn`.

### Phase 2 — branch reconciliation

`run_motion_plan.py:386–461`. Before planning, re-solve the goal **pose** with IK
seeded from `q_start`. If a collision-free same-pose IK branch exists that is much
closer in joint space, and — for a pickup → assembly move — the straight-line
insertion from that branch still reaches the same inserted config
(`_insertion_still_consistent`), swap the goal config to that branch so RRT is
not forced to unwind a branch flip.

Fires only when: `do_repair` **and** the segment is not the canonical final home
return **and** `d_direct > TRANSPORT_BRANCH_RECONCILE_MIN_RAD`.
Accepts only when: `d_alt < TRANSPORT_BRANCH_RECONCILE_RATIO · d_direct` and the
insertion-consistency check passes.
Records `branch_reconciled`, `d_alt` on the stats row; rewrites
`commands[cid][2]` with the new goal config (+ original retract list).

### Phase 3 — inflation replan (safety net)

`motion_plan_arm.py:1305–1366`. After RRT + smoothing, if
`inflation > TRANSPORT_INFLATION_TOL` and `d_direct > TRANSPORT_INFLATION_MIN_RAD`:
build candidates = current seed + one straight `direct_path` +
`TRANSPORT_REPLAN_SEEDS` fresh independent RRT seeds; rank them on **densified
joint-space length** (not the workspace metric that misled the smoother); adopt
the shortest, but only if it beats the seed by `≥ TRANSPORT_REPLAN_MIN_GAIN`
fractionally. Every draw on the private `optimize_rng`, each RRT inside its own
`_global_rng_frozen`. Records `replan_attempted`, `replan_accepted`,
`replan_len_js`.

### Phase 4 — STOMP inflation mode

`motion_plan_arm.py:874–926` (entered from `1375–1391`). If inflation is still
`> STOMP_INFLATION_TOL` after Phase 3, run the STOMP polish in a length-dominant
mode (`STOMP_W_LENGTH × 10`) on the residually-inflated, non-singular seed.
Accepts only a collision-free result that (a) cuts joint length by
`≥ TRANSPORT_REPLAN_MIN_GAIN` and (b) does not drop `min sigma_min` below
`0.9 ×` the seed's. Suppressed when `--optimize-singularity` already took the
segment (`inflation_mode = … and not optimize_singularity`). Accepted stage
recorded as `stomp_inflation`.

## Parameters

All in `planning/config.py`, "Transport trajectory repair" block
(`config.py:163–190`).

| parameter | default | phase | meaning |
|-----------|---------|-------|---------|
| `TRANSPORT_REPAIR_ENABLED` | `True` | 2–4 master | what `--repair-transport auto` follows; default ON since 2026-09-04 |
| `TRANSPORT_JS_DISTANCE_BETA` | `0.0` | 1 | JS-term blend weight in the transport metric; `0` = today's metric exactly; **independent of the flag** |
| `TRANSPORT_JS_DISTANCE_SCALE_CM_PER_RAD` | `40.0` | 1 | rad → cm so the workspace and joint terms are comparable |
| `TRANSPORT_JS_DISTANCE_WEIGHTS` | `(1,1,1,1,1,1,0.5)` | 1 | per-joint W diagonal; A7 down-weighted so required wrist travel is not over-penalised |
| `TRANSPORT_BRANCH_RECONCILE_MIN_RAD` | `2.0` | 2 | only reconcile when the endpoints are ≥ this far apart (rad) |
| `TRANSPORT_BRANCH_RECONCILE_RATIO` | `0.7` | 2 | accept the alt branch only if `d_alt < ratio · d_direct` |
| `TRANSPORT_BRANCH_RECONCILE_SEEDS` | `12` | 2 | random IK restarts in `reconcile_ik` |
| `TRANSPORT_INFLATION_TOL` | `1.6` | 3 | trigger Phase 3 when `seed_len_js / d_direct` exceeds this |
| `TRANSPORT_INFLATION_MIN_RAD` | `1.0` | 3/4 | ignore inflation on tiny segments (`d_direct` below this) |
| `TRANSPORT_REPLAN_SEEDS` | `6` | 3 | independent RRT seeds in the replan (2 if Phase 1 dissolves the inflation class) |
| `TRANSPORT_REPLAN_MIN_GAIN` | `0.15` | 3/4 | fractional joint-length reduction required to accept a replan / STOMP candidate |
| `STOMP_INFLATION_TOL` | `1.6` | 4 | gate Phase 4 on the post-Phase-3 inflation (aliases `TRANSPORT_INFLATION_TOL`) |

Phase 4 also reuses the `STOMP_*` block (`config.py:100–136`): `STOMP_N_TIMESTEPS`,
`STOMP_NOISE_STDDEV`, `STOMP_N_ROLLOUTS`, `STOMP_N_ITERATIONS`, `STOMP_LAMBDA`,
`STOMP_CONVERGENCE_TOL`, `STOMP_W_LENGTH`.

## Observability

Phase 0 instrumentation is **always on** for transport segments, flag or not.
`stats.json['transport_recovery']`:

- `segments[]` — one row per transport segment: `command_index`, `motion_type`,
  `active_part`, `d_direct`, `seed_len_js`, `inflation`, `branch_reconciled`,
  `d_alt`, `replan_attempted`, `replan_accepted`, `replan_len_js`,
  `accepted_stage`, `js_blend_beta`, plus the singularity-recovery fields when
  `--optimize-singularity` also ran.
- aggregates — `n_flagged`, `n_accepted`, `n_branch_reconciled`,
  `n_replan_accepted`.

`planning/diagnose_transport_inflation.py --log-root <dir>` walks these rows and
prints the `effective_inflation` histogram, the >×1.6 / >×2.0 / >×3.0 band
counts, per-phase attribution, and `--compare A.json B.json` for an off-vs-on
delta.

## Related: `switch` goal-IK nearest-branch fix

Not part of `--repair-transport` (which is transport-only) and always on. In
`plan_path_switch`, when the sequence's goal config (`pickup_q_move`) is in
collision, the `resolve_goal_ik` fallback re-solves the goal **pose** and now
keeps the collision-free IK branch **closest to `q_start`** instead of the first
random hit (`motion_plan_arm.py` ~1476). Same ranking idea as Phase 2, applied to
regrasp / next-pickup repositioning. Only runs on switches whose naive goal IK
collides. See `docs/transport_repair_default_on_handoff.md`.

## Status

**Default ON** (`TRANSPORT_REPAIR_ENABLED = True`, 2026-09-04), uncommitted
(branch `dual-arm-kuka`). Validation routine (Tiers 0–4) green — see the
execution log in `docs/transport_trajectory_repair_testing_plan.md`. Phase 1
`BETA` stays `0.0` (A/B not done). Committed KUKA plans
(`logs/kuka_pdz8_table111x115/*`) not yet regenerated against the new default —
next step, see the handoff.
