# Testing routine: transport trajectory repair

Validation plan for the transport trajectory repair (Phases 0–4) added on
`dual-arm-kuka`. Design doc: the "Transport Trajectory Repair" plan. Companion
feature: [`stomp_transport_singularity_recovery_quickstart.md`](stomp_transport_singularity_recovery_quickstart.md).

The feature is two independent fixes for pathological KUKA transport joint-path
lengths whose Cartesian endpoints are close:

| Phase | What | Gate | Ships |
|-------|------|------|-------|
| 0 | instrumentation — `d_direct` / `seed_len_js` / `inflation` per transport segment into `stats.json` | always on for transport segments | always |
| 1 | joint-space term blended into the transport planning metric | `config.TRANSPORT_JS_DISTANCE_BETA > 0` (independent of the flag) | after A/B |
| 2 | branch reconciliation — re-solve the goal pose seeded from `q_start`, hand RRT the closest same-pose branch | `--repair-transport` / `config.TRANSPORT_REPAIR_ENABLED` | regardless |
| 3 | inflation replan — `direct_path` + N independent RRT seeds, keep the shortest joint-space candidate | `--repair-transport` + `inflation > TRANSPORT_INFLATION_TOL` | scope set by Phase 1 |
| 4 | STOMP fallback in "inflation mode" for residual inflation | `--repair-transport` + `inflation > STOMP_INFLATION_TOL` | scope set by Phase 1 |

**Invariant under test at every tier:** with `--repair-transport off` **and**
`config.TRANSPORT_JS_DISTANCE_BETA = 0.0`, `motion.pkl` / `commands.pkl` /
`traj.npy` are byte-identical to a pre-feature run. Only `stats.json` grows.

---

## 0. Preconditions

```bash
cd ~/Fabrica-pdz
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8

# pinocchio must import (Phases 1/4 metric + the manipulability gate)
python -c "import pinocchio; print(pinocchio.__version__)"   # 4.1.0
# if `pip install pin` bumped numpy: python -m pip install "numpy==1.26.4"

python planning/check_kuka_pdz8_reproduction.py              # fast preflight
```

Reference plan directories used below:

| tag | assembly-dir | log-dir | source of the segment numbers |
|-----|--------------|---------|-------------------------------|
| `pb` (shipped) | `assets/fabrica/plumbers_block` | `logs/kuka_pdz8_table111x115/plumbers_block` | determinism gate |
| `cm` (shipped) | `assets/fabrica/cooling_manifold` | `logs/kuka_pdz8_table111x115/cooling_manifold` | determinism gate |
| `cm cid 55` | `assets/fabrica/cooling_manifold` | `logs/kuka_pdz8_cm_aruco/cooling_manifold_aruco_2` | Phase 1 / 3 target |
| `pb cid 31` | `assets/fabrica/plumbers_block` | `logs/kuka_pdz8_cm_aruco/plumbers_block_new_3` | Phase 2 target |

Regenerate the two `*_aruco` targets first if they are stale (see
`REPRODUCE_KUKA_PDZ8.md` §6).

---

## Tier 0 — unit tests (every change, < 5 min)

```bash
for t in test_manipulability test_stomp test_recover_transport test_transport_repair; do
  python -m planning.tests.$t
done
```

`planning/tests/test_transport_repair.py` covers:

| test | asserts |
|------|---------|
| `test_js_blend_metric` | β=0 is bit-identical to the workspace metric; β=0.5 penalises a pure wrist-roll move; identical config → 0 |
| `test_reconcile_ik_closest_branch_and_none` | returns the closest feasible same-pose config; `None` on an unreachable pose |
| `test_insertion_still_consistent` | accepts a reachable inserted branch; rejects when a manipulability floor is unmet |
| `test_inflation_mode_accepts_on_length_only` | gate + stage-1 replan bypassed; endpoints pinned; accepts only a real joint-length cut; `seed_inflation` recorded |
| `test_inflation_mode_leaves_global_rng_untouched` | `np.random` / `random` global state unchanged |

Extend this file when adding behaviour. New cases to add as phases land:

- **Phase 2 call site** — a rebranched goal is persisted into `commands[cid][2]`
  as a full-q tuple with the original retract list; the final home return is
  skipped (`branch_reconciled == false`, `q_goal == rest_q`).
- **Phase 3** — with a stubbed `rrt_connect` returning a known-short path, the
  block accepts it only above `TRANSPORT_REPLAN_MIN_GAIN`, ranks on the densified
  **joint** length, and consumes **zero** draws from `optimize_rng` when
  `inflation <= TRANSPORT_INFLATION_TOL`.
- **`_transport_distance_fn`** — `W` down-weights A7: a required A7 sweep and a
  gratuitous one of equal magnitude get different blended cost only via `ws`.

---

## Tier 1 — determinism / byte-identity gate (every change, ~20–40 min)

The hard safety property. Run on **both** shipped plans.

```bash
# 1. snapshot the current artifacts
for tag in plumbers_block cooling_manifold; do
  d=logs/kuka_pdz8_table111x115/$tag
  mkdir -p /tmp/ttr_ref/$tag
  cp "$d"/motion.pkl "$d"/commands.pkl "$d"/traj.npy /tmp/ttr_ref/$tag/ 2>/dev/null || true
done

# 2. regenerate with the feature fully OFF
for tag in plumbers_block cooling_manifold; do
  python planning/run_motion_plan.py \
    --assembly-dir assets/fabrica/$tag \
    --log-dir logs/kuka_pdz8_table111x115/$tag \
    --optimized --seed 0 \
    --optimize-singularity off --repair-transport off
done

# 3. diff — MUST be empty for motion.pkl / commands.pkl / traj.npy
for tag in plumbers_block cooling_manifold; do
  d=logs/kuka_pdz8_table111x115/$tag
  for f in motion.pkl commands.pkl traj.npy; do
    cmp -s /tmp/ttr_ref/$tag/$f "$d/$f" && echo "OK  $tag/$f" || echo "FAIL $tag/$f"
  done
done
```

Acceptance:

- `motion.pkl`, `commands.pkl`, `traj.npy` — **byte-identical** (`cmp` exit 0).
- `stats.json` — may grow (`transport_recovery.segments` now has one entry per
  transport segment; new keys `d_direct`, `inflation`, `branch_reconciled`,
  `d_alt`). No other key changes value.
- Also run with `--optimize-singularity on --repair-transport off` and confirm
  the result matches a pre-feature `--optimize-singularity on` run (the
  singularity path must be bit-for-bit unchanged — Phase 4 only alters
  `recover_transport_path` behind `inflation_mode`).

If this tier fails, stop. Every downstream tier assumes it passes.

`config.TRANSPORT_JS_DISTANCE_BETA` must be `0.0` for this tier — β is the one
knob that legitimately changes the OFF output.

---

## Tier 2 — targeted regression on the known-bad segments (per phase)

Run the affected plan for seed 0 with the phase under test enabled, then read
`stats.json['transport_recovery']['segments']`.

```bash
python planning/run_motion_plan.py \
  --assembly-dir assets/fabrica/cooling_manifold \
  --log-dir logs/kuka_pdz8_cm_aruco/cooling_manifold_aruco_2 \
  --optimized --seed 0 --repair-transport on --verbose

python - <<'PY'
import json
s = json.load(open('logs/kuka_pdz8_cm_aruco/cooling_manifold_aruco_2/stats.json'))
for seg in s['transport_recovery']['segments']:
    print({k: seg.get(k) for k in (
        'command_index','d_direct','inflation','branch_reconciled','d_alt',
        'replan_accepted','replan_len_js','accepted_stage',
        'seed_min_sigma_min','final_min_sigma_min','seed_len_js','final_len_js')})
PY
```

### Acceptance targets

| segment | metric | before | after (accept if) | notes |
|---------|--------|--------|-------------------|-------|
| `cm cid 55` (move, part 3) | `inflation` | ×3.3 | **≤ ×1.3** (Phase 1 alone: ~×1.2) | RRT + smoothing artifact; Phase 1 primary, Phase 3 safety net |
| `pb cid 31` (move, part 4) | `d_direct → d_alt` | 4.85 | **d_alt ≈ 2.1**, `branch_reconciled: true` | branch flip; Phase 2 only |
| `pb cid 31` | `seed_len_js` | 6.63 | **≈ 2.x** | after reconciliation |
| `pb cid 31` | path min σ (`final_min_sigma_min`) | 0.0013 | **≥ `STOMP_SIGMA_TARGET` (0.06)** | no longer crosses the singularity |
| `pb cid 7` | `d_direct → d_alt` | 3.79 | **≈ 2.6**, `branch_reconciled: true` | second Phase 2 case |
| `cm cid 46` (move, part 4) | trajectory bytes | — | **unchanged**, `branch_reconciled: false`, `inflation` ≈ ×1.10 | A7 roll sweep — irreducible; must survive every phase untouched |

### Insertion-replay invariant (Phase 2)

After any run where `branch_reconciled: true` on a pickup→assembly transport:

```bash
python - <<'PY'
import json
v = json.load(open('logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/validation.json'))
print(v['success'], v.get('insertion_segments'), v.get('insertion_samples'))
PY
```

- `success: true`
- `insertion_segments` / `insertion_samples` **unchanged** vs the pre-feature
  `validation.json` (the dense replay is keyed to `grasps_move[0].arm_q`; a
  rebranched pre-insertion config that changes it is a regression, and
  `_insertion_still_consistent` is supposed to have rejected it).

### Necessary-travel controls

Every segment with `branch_reconciled: false` **and** `inflation ≤
TRANSPORT_INFLATION_TOL` must have a byte-identical trajectory vs the Tier-1
OFF run. Diff `motion.pkl` slice-by-slice if in doubt.

---

## Tier 3 — full reliability sweep (before every default flip / PR merge)

```bash
# every assembly + seed set from REPRODUCE_KUKA_PDZ8.md
NUM_PROC=30 MOTION_SEEDS=0,1,2,3,4 \
  bash planning/run_kuka_pdz8_targets.sh ttr_sweep_$(date +%Y%m%d)

python planning/check_kuka_pdz8_reproduction.py \
  --log-root logs/ttr_sweep_YYYYMMDD --deep
```

Also run the `*_aruco` targets (`REPRODUCE_KUKA_PDZ8.md` §6a/§6b) with
`--repair-transport on`.

Acceptance:

- every seed still **solves** (no `run_motion_plan` exception);
- every `validation.json` still `success: true` — dense insertion replay intact;
- `check_kuka_pdz8_reproduction.py --deep` reports `fresh dense validation
  passes` for both shipped assemblies;
- no new invalid collisions; the cooling plan keeps its 51 intentional terminal
  ground-support samples.

Run the sweep twice with the same seeds and confirm `motion.pkl` is identical
between the two runs (per-segment RNG is private; RRT wall-clock is not
deterministic across CPUs but the seeded output is).

---

## Tier 4 — inflation histogram, before vs after

Publish the distribution shift. Requires a small diagnostic script (to build —
spec below): it walks every `stats.json` under a log root and emits, per
transport segment, `d_direct`, `seed_len_js`, `inflation`, `branch_reconciled`,
`accepted_stage`.

```bash
python planning/diagnose_transport_inflation.py --log-root logs/kuka_pdz8_table111x115 --json > /tmp/ttr_before.json
# ... regenerate with the phase enabled ...
python planning/diagnose_transport_inflation.py --log-root logs/ttr_sweep_YYYYMMDD --json > /tmp/ttr_after.json
python planning/diagnose_transport_inflation.py --compare /tmp/ttr_before.json /tmp/ttr_after.json
```

Report:

- histogram of `inflation` across all transport segments, before vs after;
- count of segments above ×1.6, above ×2.0, above ×3.0;
- the necessary-travel band (×1.05–×1.25) must not lose members and must not
  gain trajectory changes;
- per-phase attribution: `n_branch_reconciled`, `n_replan_accepted`,
  `n_flagged` / `n_accepted` (singularity), `accepted_stage == "stomp_inflation"`.

### Diagnostic script spec (`planning/diagnose_transport_inflation.py`)

- input: `--log-root DIR` (recurse for `stats.json`) or `--stats FILE ...`;
- pull `stats['transport_recovery']['segments']`; for each: `command_index`,
  `motion_type`, `active_part`, `d_direct`, `seed_len_js`, `inflation`,
  `branch_reconciled`, `d_alt`, `replan_accepted`, `accepted_stage`,
  `seed_min_sigma_min`, `final_min_sigma_min`;
- `--json` dumps the flat rows; default prints a text histogram + the tail
  (segments sorted by `inflation` desc, top 20);
- `--compare A.json B.json` joins on `(log, command_index)` and prints the
  inflation delta per segment plus the aggregate band counts;
- no new deps — stdlib `json` / `argparse` + `numpy` for the histogram.

This subsumes the ad-hoc "endpoint diagnostic" the design doc was written from.

**As built (2026-09-03):** each row also carries `effective_inflation` =
`final_len_js / d_direct` (the joint length actually shipped for the segment,
after Phase 3 replan / Phase 4 STOMP), because the `inflation` field is the
Phase-0 *seed* measurement and is byte-identical between a repair-off and a
repair-on run — it never moves. The histogram, band counts and `--compare`
delta all run on `effective_inflation`; `--compare` also prints the seed value
per row and separates "repaired down into the necessary-travel band" (expected)
from "a baseline necessary-travel segment was touched" (a regression).

---

## Rollout checkpoints

Ordered; each gate is "all tiers above green".

> **2026-09-04:** checkpoint 3 done — `config.TRANSPORT_REPAIR_ENABLED` flipped to
> `True` (repair ON by default; `--repair-transport off` opts out). Phase 1 β left
> at `0.0` (checkpoint 2 A/B not run). Checkpoint 5 (regenerate committed KUKA
> plans) still pending. See `docs/transport_repair_default_on_handoff.md`.

1. **Phase 0 merged.** Tier 0 + Tier 1 (byte-identity) + one Tier-3 sweep to
   populate `stats.json` everywhere. Build the Tier-4 diagnostic. Publish the
   baseline inflation histogram.
2. **Phase 1 A/B.** Sweep `TRANSPORT_JS_DISTANCE_BETA ∈ {0.0, 0.3, 0.4, 0.5}`
   (flag still off). For each: Tier 2 (`cm cid 55` inflation), Tier 4 histogram,
   Tier 3 pass. Adopt a β if `cm cid 55 → ~×1.2`, the necessary-travel band is
   untouched, and every seed still solves. If adopted → set `TRANSPORT_JS_DISTANCE_BETA`
   default and mark Phases 3–4 "safety net only" (`TRANSPORT_REPLAN_SEEDS = 2`,
   `direct_path` attempt only).
3. **Phase 2 PR.** `--repair-transport` default off. Tier 2 (`pb cid 31`,
   `pb cid 7`, insertion-replay invariant), Tier 1, Tier 3 with the flag forced
   on. Then flip `config.TRANSPORT_REPAIR_ENABLED = True` for KUKA in its own
   commit and re-run Tier 3.
4. **Phases 3–4 PR.** Same off → sweep → on cadence. Final `TRANSPORT_REPLAN_SEEDS`
   / `STOMP_INFLATION_TOL` scope decided by the Phase 1 outcome.
5. **Plan regeneration commit.** Once defaults are flipped, regenerate the
   committed KUKA plans (`logs/kuka_pdz8_table111x115/*`) in a dedicated commit
   and re-run `check_kuka_pdz8_reproduction.py --deep`. Update
   `REPRODUCE_KUKA_PDZ8.md` expected sample counts if they moved.

---

## Failure triage

| symptom | likely cause | check |
|---------|--------------|-------|
| Tier 1 diff non-empty with all flags off | a new code path runs unconditionally / consumes RNG | `git stash` the feature, confirm the ref; then bisect the phase blocks. `transport_metric=True` must not draw randomness and must skip the β wrapper at β=0 |
| Tier 1 diff non-empty only with `--optimize-singularity on` | Phase 4 leaked into singularity mode | `recover_transport_path` must take the `inflation_mode` branch only when the caller passes it, and `plan_path_with_grasp` passes `inflation_mode and not optimize_singularity` |
| `validation.json` `success: false` after a reconciliation | `_insertion_still_consistent` too permissive, or the assembly lookahead picked the wrong command | verify `commands[cid+1]` is the same-arm `assembly`; tighten `tol_rad`; wire `orig_assembly_min_sigma` |
| `cm cid 46` trajectory changed | a phase fired on a necessary-travel segment | its `inflation` should be ≈×1.10 (< `TRANSPORT_INFLATION_TOL`) and `d_alt` should not beat `TRANSPORT_BRANCH_RECONCILE_RATIO * d_direct`; check the ratio / TOL config |
| `reconcile_ik` never returns a branch | pose out of the collision-free IK set from any seed, or `n_random` too small | bump `TRANSPORT_BRANCH_RECONCILE_SEEDS`; log per-seed pose error |
| Phase 3 slow | `TRANSPORT_REPLAN_SEEDS` too high or the 5 s RRT budget compounding | it only fires above `TRANSPORT_INFLATION_TOL`; drop `TRANSPORT_REPLAN_SEEDS` to 2 |
| sweep output differs run-to-run | a draw escaped the private per-segment `Generator` / `_global_rng_frozen` | grep the new blocks for bare `np.random.` / `random.` |

---

## What CI should run on every commit touching `planning/`

- Tier 0 (all four `planning/tests/test_*.py`).
- Tier 1 seed-0 byte-identity on `plumbers_block` (fast: one assembly, one seed,
  both flags off) — fail the build on any `motion.pkl` / `commands.pkl` diff.

Tiers 2–4 are pre-merge / pre-flip manual gates (they need the full plan set and
minutes-to-hours of wall-clock).

---

## Execution log — 2026-09-03 (`dual-arm-kuka`)

First full pass of this routine against the in-tree feature.

### Bug found and fixed

**Phase 2 `reconcile_ik` leaked the global RNG stream.** `reconcile_ik` runs
~30 structured-seed IK solves through `self.inverse_kinematics` →
`arm_chain.inverse_kinematics(n_restart=…)`, whose restarts draw from the
global `np.random` / `random` streams (not the private `rng` it is handed). So
every transport segment with `d_direct > TRANSPORT_BRANCH_RECONCILE_MIN_RAD`
advanced the global RNG even when it reconciled nothing, and `--repair-transport
on` stopped being a superset of `off`: 15/43 (`pb`) and 25/74 (`cm`) motion
entries changed on the aruco targets with divergence starting *upstream* of the
only segment that took a repair action, cascading through `switch` segments.
Matches the "sweep output differs run-to-run" triage row.

Fix: wrap the whole Phase 2 attempt (`reconcile_ik` +
`_insertion_still_consistent`) in `_global_rng_frozen(3_000_000*seed + cid)` in
`run_motion_plan.py`, the same isolation Phases 3–4 already use. Regression
guard: `test_reconcile_ik_call_site_must_freeze_global_rng` in
`planning/tests/test_transport_repair.py`.

### Tier results

| Tier | Outcome |
|------|---------|
| 0 | green — `test_transport_repair` extended to 9 checks (added the A7-downweight metric case, the reconcile call-site persist/home-skip case, the Phase-3 gain-gate + RNG-freeze case, and the reconcile RNG-freeze regression guard) |
| 1 | green — `--repair-transport off` + β=0 is byte-identical (`motion.pkl` / `commands.pkl`) to a build with the transport-repair blocks removed, on both shipped assemblies, and also under `--optimize-singularity on` (Phase 4 does not leak into singularity mode). Established via a throwaway worktree with only the Phase 0–4 hunks reverted, since the branch has unrelated uncommitted changes (hover-park pose, `RETRACT_CLEARANCE`) that move it past the committed `bc5505b` plans. `traj.npy` is out of scope (gitignored, renderer-produced). |
| 2 | green *after the fix* — strictly sequential `off` vs `on` on the aruco targets: `pb` 0/43 entries change (no inflation pathology on the current fixture); `cm` exactly the 2 Phase-3 replan segments change (`cid 19` ×3.57→×1.07, `cid 55` ×6.31→×1.09), nothing else; `validation.json success: true`, insertion replay unchanged (`pb` 4/952, `cm` 6/796). No branch reconciliation fires on the regenerated aruco fixtures — their pathologies moved, so the literal `pb cid 31/7` and `cm cid 46` targets in the table above no longer map to those segments. |
| 3 | green (motion-planning scope) — `run_kuka_pdz8_targets.sh` could not complete: `run_regrasp_seq_plan.py` throws `preferred grasp pair absent at step 0` for `cooling_manifold` (the retargeted `grasps.pkl` lacks the indices pinned in `kuka_pdz8_cooling_manifold_sequence.json`) — a pre-existing issue upstream of motion planning, unrelated to transport repair. Ran instead as a motion-planning-only sweep on the committed `logs/kuka_pdz8_table111x115/*` (both assemblies), seeds 0–4 via `run_motion_plan_reliable.py`, `off` then `on`: every run solves, `check_kuka_pdz8_reproduction.py --deep` reports `fresh dense validation passes` for both, `cm` keeps its 51 intentional terminal ground-support samples, `n_replan_accepted` 0→3, and baseline `motion.pkl` is byte-identical run-to-run. Per-seed 0–4 on the aruco targets with `--repair-transport on`: every seed solves + validates. |
| 4 | green — 26 transport segments (both shipped plans, seed 0). `effective_inflation` band `>×1.6` 3→0, `>×3.0` 2→0; max ×7.56→×1.24, mean 1.51→1.02. All 3 pathological `cm` segments (`cid 22` ×6.59, `cid 55` ×5.45, `cid 58` ×7.56) drop to ≤×1.24 via Phase 3 replan; 23 segments byte-stable; no baseline necessary-travel segment lost or touched. |

### Environment caveats

- **Determinism holds only at low CPU load.** `smooth_path` at
  `motion_plan_arm.py:1265` is called with `max_time=120`; if that wall-clock
  cap binds (large plan, machine under load) the smoothed path — and every
  downstream global-RNG draw — shifts. Two sequential single-process runs of the
  same config are byte-identical; running several `run_motion_plan.py` at once is
  not. `run_kuka_pdz8_targets.sh` plans sequentially, so the sweep is unaffected,
  but the Tier-1/2 byte-identity gates must be run without other planners active.
- The `run_kuka_pdz8_targets.sh` grasp-retarget → `run_regrasp_seq_plan.py` step
  needs the `cooling_manifold` preferred-sequence JSON re-pinned to grasp indices
  that survive retargeting before a from-scratch Tier-3 reproduction can run.
