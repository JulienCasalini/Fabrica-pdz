> **2026-09-14 update: threading does not work for this workload — see "Revision 2" below.**
> Phase 1 (extraction) was implemented and lands unchanged. Phase 2 was implemented with
> `ThreadPoolExecutor` per this document's original per-target-planner design and *tested against
> real hardware-derived data* (`logs/kuka_pdz8_cm_aruco/plumbers_block_new_3`). Correctness held
> (R1-R6 verified: every deterministic IK/pose field matched bit-for-bit between serial and
> parallel runs). **Performance did not**: `--parallel --n-workers 4` took 110-123s wall-clock,
> matching or *exceeding* the 108.7s serial baseline. Root cause, confirmed by code inspection and
> per-stage timing: `planning/path/rrt_connect.py` (used by `_blend_lift_to_continuation`, ~80% of
> per-pickup runtime) is pure Python with no C extension or OMPL binding — a GIL-bound hot loop.
> Threads cannot parallelize it; under contention, one measured pickup's blend stage went from a
> ~20s serial-equivalent cost to 82s. See "Revision 2" for the multiprocessing design that replaces
> the threading executor below. Phase 1's extraction and the requirements/correctness test plan are
> still valid and are reused as-is.

# Fixture Relocation Patcher: Parallelization Implementation Plan (Revised)

**Goal:** Reduce `patch_motion_for_fixture_correction()` execution time from ~114s to ~40s by
processing move pickups concurrently on worker threads.

**Status:** Revised 2026-09-14 against the current `kuka-learning-port` state of
`planning/patch_motion_for_fixture_correction.py` (1050 lines) and
`planning/robot/motion_plan_arm.py`. The original plan's threading model does not match this
codebase and has been replaced (see "What changed" below). The untracked draft
`planning/patch_motion_parallel.py` is **stale and unusable** — see below — and should be
deleted or kept only as prose reference, not adapted.

**Timeline:** 3 work sessions
**Risk Level:** Medium (correctness-sensitive: this patcher feeds real hardware execution)
**Rollback:** Serial remains the default; parallel is strictly opt-in via `--parallel`

---

## What changed vs. the original plan, and why

### 1. The shared-`ArmMotionPlanner` assumption is wrong — this is the load-bearing finding

The original plan assumed `motion_planner_move`/`motion_planner_hold` are safe to share
read-mostly across worker threads, with locks added only "if race conditions found"
(Phase 3.4). That's incorrect for this codebase:

- `ArmMotionPlanner.__init__` (`motion_plan_arm.py:164-236`) builds **persistent, mutable**
  `trimesh.collision.CollisionManager` instances as `self.` attributes: `arm_col_manager`,
  `gripper_col_manager`, `arm_col_manager_buffered`, `gripper_col_manager_buffered`,
  `other_col_manager(_buffered)`, `ground_col_manager(_buffered)`.
- Every collision check mutates them in place: `get_fns()` (`motion_plan_arm.py:318+`) returns a
  `collision_fn` closure that calls `self.apply_transforms_to_col_manager(...)` (i.e.
  `set_transform(...)`) immediately followed by `in_collision_*(...)` on those same manager
  objects. This closure is invoked on **every IK candidate and every waypoint** — it's the
  dominant cost, not an edge case.
- `_check_collision()` (line 578) and every `inverse_kinematics*` call in
  `patch_motion_for_fixture_correction.py` go through this path.
- `_blend_lift_to_continuation()` (line 542) calls `plan_path_with_grasp(..., optimize_singularity=
  STOMP_ENABLED, ...)`, which writes `self._last_recovery_stats` / `self._last_repair_stats` —
  also instance-level mutable state.
- Critically, in the current code **one `motion_planner_move` instance is shared across every
  move pickup** (`patch_motion_for_fixture_correction.py:830, 860`) — there's no per-target
  planner to begin with.

If two threads share this instance, `set_transform` calls from different pickups interleave with
`in_collision_*` queries, producing wrong and non-deterministic collision results — silently, not
as a crash. Since this is a check-then-use race on the *primary* collision path, a lock around it
(the original Phase 3.4 fallback) would serialize essentially the whole workload: the plan's own
numbers say path planning/collision-heavy work is ~85s of the 114s baseline. A lock there gives
back almost none of the target speedup.

**Fix:** give each worker its own `ArmMotionPlanner` instance instead of sharing one. Measured
construction cost on this machine (kuka arm, wsg50 gripper, `fabrica-kuka-pdz8` env):
**~0.25s per instance**. For 4-5 move pickups that's ~1-1.3s of one-time overhead — negligible
against ~85s of collision/IK work, so no lock is needed anywhere in the hot path.

  - `arm_chain_move`/`arm_chain_hold` (ikpy-based chain wrapper) are not touched here — the only
    verified mutation path is through `ArmMotionPlanner`. `forward_kinematics`/`active_to_full`/
    `active_from_full` appear to be pure computations on the input array; this should still be
    spot-checked in Phase 1 (grep the chain class for `self.` writes) before trusting it under
    concurrent use, since a chain-level mutation would be a second, subtler race.
  - RNG usage in this file is already thread-safe: every seed generator is a private
    `np.random.default_rng(...)` instance (e.g. line 404, 562), never the global `np.random`
    stream — unlike the earlier `reconcile_ik` global-RNG leak found during transport trajectory
    repair testing. No fix needed here, just confirming it during Phase 1 review.

### 2. `planning/patch_motion_parallel.py` (untracked) cannot be adapted

This draft predates the current serial implementation:
- It imports `_apply_transformation_to_path` from `patch_motion_for_fixture_correction`, which
  does not exist in the current file (would raise `ImportError` on import).
- It's missing the `_blend_lift_to_continuation` step (RRT-Connect + STOMP joint-space blend,
  line 542) entirely — the current serial loop plans a real path there; the draft just calls a
  (nonexistent) transform function instead.
- It still shares one `motion_planner` per role across all its move tasks — same race as above.

Recommendation: delete it, or keep it only as a discarded sketch. Do not import from it or try to
fix it incrementally; write the parallel path fresh against the current
`patch_motion_for_fixture_correction()` body (lines 862-1001), which is the real source of truth.

### 3. Everything else in the original plan (CLI flags, serial-equivalence testing via SHA256,
   ordering/reassembly, `FABRICA_FORCE_SERIAL` fallback, docstring/docs) is still sound and is
   kept, adjusted only where it depended on the shared-planner assumption.

---

## Phase 1: Extraction & Refactoring (Session 1)

### 1.1 Extract `_patch_single_pickup()`
Extract the loop body at `patch_motion_for_fixture_correction.py:862-1001` into a standalone
function. Two changes from the original plan:

- The function must **build its own `ArmMotionPlanner`** for move pickups rather than receiving
  a shared one — or (simpler, and what's recommended) the caller builds one fresh planner per
  target before dispatch and passes it in, so `_patch_single_pickup` stays planner-agnostic and
  identical in shape to today's loop body.
- Since `arm_chain_move`/`arm_chain_hold` are shared read-only per role (not per target), keep
  passing the existing `arm_chain_move`/`arm_chain_hold` objects unchanged, pending the Phase 1
  chain-mutation spot check above. If that check finds any `self.` writes in the ikpy chain
  wrapper during IK/FK, chains must also become per-target and this line item blocks Phase 2.

```python
def _patch_single_pickup(target_idx, motion_planner, arm_chain, ft_sensor, grasp, part_id,
                          paths, paths_orig, records_by_approach, pickup_pose_corrected,
                          part_final_pose, approved_candidates, dx_cm, dy_cm, dyaw, seed):
    """Process one pickup and return a results dict. No behavior change from today's loop body."""
    # ...ported from patch_motion_for_fixture_correction.py:862-1001...
    return {
        'target_idx': target_idx,
        'lift_idx': lift_idx,
        'corrected_approach': corrected_approach,
        'corrected_lift': corrected_lift,
        'report_entry': {...},   # exact dict currently appended to report_pickups
    }
```

**Deliverable:** loop calls this function serially; output (motion.pkl, correction_report.json)
byte-identical to current `main`/`patch_motion_for_fixture_correction` output on a real log dir.

### 1.2 Result reassembly
Same as the original plan — reassemble in `target_idx` order regardless of completion order, and
apply `paths[target_idx] = ...` / `paths[lift_idx] = ...` mutations from the main thread only
(never inside worker functions), since `paths` is a single shared list.

```python
def _reassemble_results(results_by_target_idx, targets, paths):
    report_pickups = []
    for target_idx, *_ in targets:
        r = results_by_target_idx[target_idx]
        paths[target_idx] = [... corrected_approach ...]
        paths[r['lift_idx']] = [... corrected_lift ...]
        report_pickups.append(r['report_entry'])
    return report_pickups
```

**Deliverable:** utility ready for Phase 2; `paths` mutation confirmed single-threaded.

---

## Phase 2: Parallel Executor (Session 1-2)

### 2.1 Per-target planner construction + `ThreadPoolExecutor`

```python
def _process_pickups_parallel(targets, shared_ctx, n_workers=None):
    """targets: [(target_idx, role, arm_chain, ft_sensor, grasp, part_id), ...]
    role is 'hold' or 'move'. shared_ctx holds paths/records/poses/etc (read-only across threads
    except for the paths[] writes done afterward by _reassemble_results, never inside a worker).
    """
    hold_target = targets[0]
    hold_planner = ArmMotionPlanner(shared_ctx['arm_chain_hold'], shared_ctx['gripper_type'],
                                     shared_ctx['has_ft_sensor']['hold'], shared_ctx['arm_box_hold'])
    hold_result = _patch_single_pickup(*hold_target[:1], hold_planner, *hold_target[2:], ...)
    results = {hold_target[0]: hold_result}

    move_targets = targets[1:]
    if not move_targets:
        return results

    if n_workers is None:
        n_workers = min(10, max(2, len(move_targets)))

    # One fresh ArmMotionPlanner per move target -- never shared across threads.
    move_planners = {
        t[0]: ArmMotionPlanner(shared_ctx['arm_chain_move'], shared_ctx['gripper_type'],
                                shared_ctx['has_ft_sensor']['move'], shared_ctx['arm_box_move'])
        for t in move_targets
    }

    with ThreadPoolExecutor(max_workers=n_workers) as executor:
        futures = {
            executor.submit(_patch_single_pickup, t[0], move_planners[t[0]], *t[2:], ...): t[0]
            for t in move_targets
        }
        for future in as_completed(futures):
            target_idx = futures[future]
            try:
                results[target_idx] = future.result()
            except Exception:
                for f in futures:
                    f.cancel()
                raise
    return results
```

Notes vs. the original plan:
- No shared `motion_planner`/`motion_planner_move` is ever passed into a worker thread.
- `n_workers > len(move_targets)` wastes construction time for nothing (extra idle planners);
  cap `n_workers` at `len(move_targets)` rather than defaulting up to 10.
- On any worker exception, cancel the rest and re-raise (fail closed) — this patcher feeds
  hardware execution, so a partial/best-effort result must never be written to `motion.pkl`.
  Original Phase 2.1 already re-raised; made explicit here with cancellation of pending futures.

### 2.2 CLI flags — unchanged from the original plan
`--parallel` (off by default), `--n-workers` (default: auto = `len(move_targets)`, capped
at 10). Keep serial as the unconditional default for any call that omits `--parallel`.

---

## Phase 3: Testing & Validation (Session 2)

See **Requirements & Test Plan** below — merged into one section since the tests exist to verify
the requirements, and duplicating them (as the original plan did across Phase 3 and Phase 5) just
invites drift between the two copies.

---

## Phase 4: Integration & Documentation (Session 2-3)

Same shape as the original plan's Phase 4, with corrections:

- **Docstring** must describe the per-target-planner design, not "shared, read-mostly collision
  managers" (that description was the bug).
- **`FABRICA_FORCE_SERIAL=1`** emergency fallback: kept as-is.
- **`docs/fixture_relocation_parallel_mode.md`**: kept, with performance expectations left as
  `TBD` until Phase 3 benchmarking (see below) fills them in — the original plan's numbers
  (~40s, 2.8x) were aspirational placeholders, not measurements; don't publish them as fact
  pending the real run.

---

## Requirements

### Functional
- **R1 (Correctness / bit-for-bit equivalence):** For any log dir, `--parallel --n-workers N`
  (any `N >= 1`) must produce a `motion.pkl` (decoded content, not necessarily raw file bytes --
  see the pickle-memoization note under T1) and a byte-identical `correction_report.json`,
  matching the serial (`--parallel` omitted) run on the same inputs and seed. Order of
  `report_pickups` entries must match `targets` order (hold first, then move pickups in original
  sequence order) regardless of worker completion order. As of the `_global_rng_frozen` fix
  (2026-09-14, see risk register), this now includes the `_blend_lift_to_continuation` output
  (waypoint counts and exact path), which previously varied run-to-run independent of
  parallelization.
- **R2 (Fail-closed):** If any pickup's processing raises, the run must abort without writing
  `motion.pkl`/`correction_report.json` — matching current serial behavior of raising before the
  `os.makedirs`/pickle-dump block (line 1003+). No partial output on partial failure, parallel or
  serial.
- **R3 (No shared mutable planner across threads):** Each thread that touches an `ArmMotionPlanner`
  instance must be the only thread that ever touches that instance, for the lifetime of the run.
- **R4 (`paths` list mutation confined to the main thread):** Worker functions return data; only
  `_reassemble_results` (main thread) writes into the shared `paths` list.
- **R5 (Backward compatible CLI):** Existing invocations without `--parallel` are unaffected —
  same code path, same output, same flags.
- **R6 (Emergency kill switch):** `FABRICA_FORCE_SERIAL=1` forces serial execution regardless of
  `--parallel`/`--n-workers`, for production rollback without a code change.

### Non-functional
- **R7 (Performance):** ≥2x wall-clock speedup on a real 4-move-pickup plan (`plumbers_block_new_3`
  or equivalent), measured Phase 3, before enabling `--parallel` by default anywhere in
  `scripts/live_fixture_relocation/`. Target 2.5-3x; do not assume 2.8x/40s until measured — GIL
  contention from ikpy/scipy/numpy calls in `inverse_kinematics`/`least_squares` may not release
  the GIL as cleanly as the collision-manager (fcl/C) calls do, so measured speedup could land
  below the collision-only theoretical ceiling.
- **R8 (Bounded overhead):** Per-move-pickup `ArmMotionPlanner` construction overhead must stay
  a small fraction of total runtime (observed ~0.25s/instance vs. ~17-20s/pickup of IK+collision
  work — budget check, not a hard gate).
- **R9 (No new global/shared state):** No new module-level mutable state (e.g. a shared
  `_PROCESSING_TARGETS` set as in the original plan's Phase 3.3) is required or should be added —
  per-target planners make that check moot; don't add complexity to prove something that's true
  by construction.

---

## Test Plan

### T1 — Serial/parallel equivalence (verifies R1, R4)
```bash
# Baseline
python -m planning.patch_motion_for_fixture_correction \
    --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
    --assembly-dir assets/fabrica/plumbers_block \
    --correction fixture_pose_correction.json --out-dir /tmp/baseline_serial

# n_workers=1 (forces the parallel code path with a single move worker)
python -m planning.patch_motion_for_fixture_correction ... --out-dir /tmp/test_w1 \
    --parallel --n-workers 1

# n_workers=4
python -m planning.patch_motion_for_fixture_correction ... --out-dir /tmp/test_w4 \
    --parallel --n-workers 4

python3 -c "
import pickle, sys
a, b = pickle.load(open(sys.argv[1], 'rb')), pickle.load(open(sys.argv[2], 'rb'))
sys.exit(0 if a == b else 1)
" /tmp/baseline_serial/motion.pkl /tmp/test_w4/motion.pkl && echo 'motion.pkl content matches'
diff <(python -m json.tool /tmp/baseline_serial/correction_report.json) \
     <(python -m json.tool /tmp/test_w4/correction_report.json)
```
**Pass:** decoded `motion.pkl` content is equal (Python `==` on the unpickled objects — see below
for why raw SHA256 is the wrong check across serial/parallel); reports diff empty except (if
present) any wall-clock/timing-only fields, which must be excluded from the comparison up front,
not eyeballed away after a mismatch.

**Do not compare `motion.pkl` by raw file SHA256 across serial vs. parallel.** Confirmed
empirically (2026-09-14, after the RNG-seeding fix below): decoded content was bit-for-bit
identical (verified by unpickling both files and diffing every one of the 43 path entries
directly, plus an unconditional `==` over the full lists) between a serial run and a
`--parallel --n-workers 4` run, yet the raw `motion.pkl` file SHA256s still differed by ~20
bytes. Root cause: `pickle`'s memoization uses `BINGET` (1-byte) vs `LONG_BINGET` (4-byte)
opcodes depending on an object's *memo table index*, which depends on incidental object
identity/allocation order -- and a parallel run's per-pickup results cross a `pickle`
serialize/deserialize round-trip (worker process -> main process) that a serial run's don't,
producing a handful of otherwise-equal-value objects at different memo indices. Two serial runs
(no such round-trip) do still match byte-for-byte. This is a pickle implementation artifact, not
a correctness signal -- compare decoded content, not file hashes, for any serial-vs-parallel
check.

Run this across at least 2 different plans/log dirs (different pickup counts, including a plan
with exactly 1 move pickup) — a single fixture is not enough given this feeds hardware execution.

### T2 — Fail-closed on worker exception (verifies R2)
Inject a forced failure in one move pickup (e.g. monkeypatch `_resolve_pickup_q_least_motion` to
raise for one `part_id`, or use a `--correction` value engineered to fail IK for one part) under
`--parallel --n-workers 4`. Assert: process exits non-zero, `--out-dir` contains no
`motion.pkl`/`correction_report.json`, and pending futures are not silently swallowed (check
stderr for the worker's exception, not just the re-raised one).

### T3 — Planner isolation (verifies R3)
Add a temporary assertion inside `ArmMotionPlanner.get_fns`'s `collision_fn` (test-only, guarded
behind an env var, removed before merge) that records `id(self)` and the calling thread id in a
`threading.Lock`-protected dict; assert after a `--parallel --n-workers 4` run that no `id(self)`
was ever called from more than one thread id. This is the direct regression test for the bug the
original plan missed — worth keeping as a cheap, always-on debug-mode check
(`FABRICA_DEBUG_PLANNER_ISOLATION=1`) rather than a one-off, since it would have caught this class
of bug immediately.

### T4 — Performance benchmark (verifies R7, R8)
```bash
for n in 1 2 4 6; do
  /usr/bin/time -v python -m planning.patch_motion_for_fixture_correction \
      --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
      --assembly-dir assets/fabrica/plumbers_block \
      --correction fixture_pose_correction.json \
      --out-dir /tmp/bench_w$n --parallel --n-workers $n
done
```
Record wall-clock total, plus the per-pickup `timing` breakdown (ik/hover/descent/lift) already
planned in Phase 4.1's logging. Report actual numbers in
`docs/fixture_relocation_parallelization_results_<date>.md` — do not carry forward the original
plan's placeholder 40s/2.8x figures.

### T5 — `FABRICA_FORCE_SERIAL` override (verifies R6)
Run with both `--parallel --n-workers 4` and `FABRICA_FORCE_SERIAL=1` set; assert wall-clock time
matches the serial baseline (within noise) and output SHA256 matches T1's baseline.

### T6 — Backward compatibility (verifies R5)
Run every existing caller unchanged (`scripts/live_fixture_relocation/03_corrected_plan.sh` and
any other script invoking this module) with no flags added; diff output against a pre-change
checkout on the same inputs.

### T7 — Full pipeline / hardware smoke test
Once T1-T6 pass: run the full `03_corrected_plan.sh --plan plumbers_block_new_3 --gripper --yield`
pipeline with the patcher's `--parallel` wired in, hardware attached if available. This is a gate
before ever making `--parallel` the *default* in any script — not before landing the feature
opt-in.

---

## Checkpoint Gates

| Gate | Condition | Session |
|------|-----------|---------|
| Phase 1 complete | `_patch_single_pickup` extracted, serial loop calls it, T1 baseline-vs-refactor diff is empty | 1 |
| Phase 2 complete | Per-target-planner parallel executor works; T3 isolation check passes | 1-2 |
| Correctness verified | T1, T2 pass across ≥2 plans | 2 |
| Performance verified | T4 shows ≥2x speedup (R7); numbers recorded, not assumed | 2 |
| Fallback verified | T5, T6 pass | 2-3 |
| Integration ready | T7 passes (hardware if available) | 3 |
| Handoff ready | Docs updated with real numbers, `patch_motion_parallel.py` removed or clearly marked dead | 3 |

---

## Risk Register (updated)

| Risk | Mitigation | Status |
|------|-----------|--------|
| Shared `ArmMotionPlanner` collision-manager race | Per-target planner instances, never shared across threads | Resolved by design (this revision) |
| ikpy chain (`arm_chain_move`/`hold`) mutable state under concurrent FK/IK | Spot-check in Phase 1 before Phase 2 starts; make chains per-target too if any `self.` write is found | Open — must close before Phase 2 |
| GIL contention limits real speedup below collision-only ceiling | Measure in T4 before promising a number in docs | Open — measure, don't assume |
| Incorrect results in parallel | T1 SHA256 + JSON diff across multiple plans | Planned |
| Production failures after rollout | `FABRICA_FORCE_SERIAL=1`, `--parallel` stays opt-in until T7 | Planned |
| Stale draft (`patch_motion_parallel.py`) reused by mistake | Delete or clearly mark dead in this doc | This revision |

---

## Files to Modify

- `planning/patch_motion_for_fixture_correction.py`: extract `_patch_single_pickup`,
  `_reassemble_results`, `_process_pickups_parallel`; add `--parallel`/`--n-workers`; update
  module docstring.
- `planning/patch_motion_parallel.py`: delete (stale, does not import) — or, if the user wants a
  paper trail, leave it but prepend a comment marking it dead and superseded by the inline
  implementation above.
- `docs/fixture_relocation_parallel_mode.md` (new): usage guide, numbers filled in after T4.
- `docs/fixture_relocation_parallelization_results_<date>.md` (new): T4 results, filled in after
  benchmarking, not before.
- Optional: `FABRICA_DEBUG_PLANNER_ISOLATION` check (T3) — recommend keeping it in permanently
  as a cheap always-available regression guard, not a one-off test script.

---
---

# Revision 2: Multiprocessing Executor (2026-09-14)

**Why:** measured on real data (see banner at the top of this doc), `ThreadPoolExecutor` gives no
speedup — sometimes a regression — because the dominant cost, `_blend_lift_to_continuation`'s
RRT-Connect search (`planning/path/rrt_connect.py`), is pure Python with no C extension or OMPL
binding, so it holds the GIL almost continuously. Real parallelism here requires OS-level
processes. This section replaces Phase 2/Phase 3's `ThreadPoolExecutor` design with
`ProcessPoolExecutor`. **Phase 1 (extraction into `_patch_single_pickup`/`_reassemble_results`)
is unaffected and is reused as-is** — it doesn't know or care whether its caller is a thread or a
process.

## Key constraint, confirmed empirically

`arm_chain` (the ikpy-derived `Chain`) **is not picklable**:

```
pickle.dumps(arm_chain)
PicklingError: Can't pickle <function _lambdifygenerated at 0x...>: attribute lookup
_lambdifygenerated on __main__ failed
```

ikpy compiles forward-kinematics/Jacobian expressions via `sympy.lambdify`, which produces
closures over compiled code objects — these cannot cross a `pickle`/process boundary. This rules
out the natural-looking design of "build planners in the main process, hand one to each worker via
`submit()`" — that's exactly what made the threading design simple, and it doesn't survive the
move to processes. `ArmMotionPlanner` (which wraps `arm_chain` plus several `trimesh` collision
managers) is unpicklable for the same underlying reason.

**Consequence:** every worker *process* must build its own `arm_chain` and `ArmMotionPlanner`
from picklable primitives (`arm_type: str`, `role: str`, `gripper_type: str`,
`has_ft_sensor: bool`, `arm_box`) — the same construction call already used in
`patch_motion_for_fixture_correction()` (`get_arm_chain(arm_type, role)` +
`ArmMotionPlanner(...)`), just run once per worker process instead of once per run.

## Measured costs (informs the design, not guesses)

- **Cold per-process construction** (fresh Python process: import `planning.robot.motion_plan_arm`
  + `get_arm_chain` + `ArmMotionPlanner(...)`): **~0.9-1.0s** (0.6s import, 0.04s chain, 0.27s
  planner; env `fabrica-kuka-pdz8`, this machine). Paid once per worker process at pool
  construction, not once per pickup — negligible against ~15-100s of per-pickup work.
- **Task payload size**: `pickle.dumps(paths)` on the real `plumbers_block_new_3/motion.pkl`
  (43 entries) is **~400KB**. Passing `paths`/`paths_orig` whole to every task (rather than
  slicing out just the entries `_patch_single_pickup` touches) is cheap enough to not bother
  optimizing — do the simple thing first.
- **Cores available**: 16 (this machine) — no contention risk from `n_workers` in the 2-5 range.
- **Python**: 3.10.0 in `fabrica-kuka-pdz8` — `ProcessPoolExecutor(mp_context=..., initializer=...,
  initargs=...)` and `shutdown(cancel_futures=True)` are both available (3.7+ and 3.9+
  respectively).

## Design

### Worker-side state via pool initializer, not per-task arguments

```python
_worker_planner = None  # set once per worker process by _worker_init
_worker_arm_chain = None

def _worker_init(arm_type, role, gripper_type, has_ft_sensor, arm_box):
    """Runs once in each freshly spawned worker process (ProcessPoolExecutor initializer).
    Builds this process's own arm_chain/ArmMotionPlanner -- these are not picklable (confirmed:
    ikpy compiles FK/Jacobian via sympy.lambdify, producing unpicklable closures) and must never
    be constructed in the parent and passed in."""
    global _worker_planner, _worker_arm_chain
    _worker_arm_chain = get_arm_chain(arm_type, role)
    _worker_planner = ArmMotionPlanner(_worker_arm_chain, gripper_type, has_ft_sensor, arm_box)

def _patch_single_pickup_worker(target_idx, ft_sensor, grasp, part_id, patch_kwargs):
    """Process-pool task entry point: pulls this worker's own planner/chain (set once by
    _worker_init) instead of receiving one -- _patch_single_pickup itself is unchanged and is
    shared with the serial path."""
    return _patch_single_pickup(
        target_idx, _worker_planner, _worker_arm_chain, ft_sensor, grasp, part_id, **patch_kwargs)
```

### Executor

```python
import multiprocessing

def _process_pickups_multiprocess(targets, patch_kwargs, arm_type, gripper_type,
                                   has_ft_sensor_move, arm_box_move, n_workers=None):
    """Process the hold pickup serially (in this process, using its own already-built planner --
    no need to pay pool startup for a single pickup), then move pickups across worker processes.
    Uses 'spawn' explicitly (not the platform default, which is 'fork' on Linux): fork after
    trimesh/fcl/sympy have already loaded native/compiled state in this process is a known class
    of hazard (deadlocks, corrupted native-library state) that spawn avoids by starting each
    worker from a clean interpreter. See docs/PARALLELIZATION_PLAN.md Revision 2."""
    hold_idx, hold_planner, hold_chain, hold_ft, hold_grasp, hold_part = targets[0]
    results = {
        hold_idx: _patch_single_pickup(
            hold_idx, hold_planner, hold_chain, hold_ft, hold_grasp, hold_part, **patch_kwargs)
    }

    move_targets = targets[1:]
    if not move_targets:
        return results
    if n_workers is None or n_workers <= 0:
        n_workers = len(move_targets)
    n_workers = min(n_workers, len(move_targets))

    ctx = multiprocessing.get_context('spawn')
    with ProcessPoolExecutor(
        max_workers=n_workers, mp_context=ctx,
        initializer=_worker_init,
        initargs=(arm_type, 'move', gripper_type, has_ft_sensor_move, arm_box_move),
    ) as executor:
        futures = {
            executor.submit(
                _patch_single_pickup_worker, target_idx, ft_sensor, grasp, part_id, patch_kwargs
            ): target_idx
            for target_idx, _, _, ft_sensor, grasp, part_id in move_targets
        }
        try:
            for future in as_completed(futures):
                results[futures[future]] = future.result()
        except BaseException:
            executor.shutdown(cancel_futures=True)  # 3.9+; drops not-yet-started tasks
            raise
    return results
```

Notes:
- `move_targets` no longer carries a per-target `motion_planner`/`arm_chain` (those were only ever
  the shared placeholders from `targets`) — the process pool builds and owns its own. The `targets`
  tuple shape can stay as-is for the hold pickup and for the serial path; the multiprocess path
  simply ignores the planner/arm_chain fields on each move target.
- `paths`/`paths_orig` mutation is unaffected by this change — `_reassemble_results` still applies
  results to `paths` from the main process only, which is now enforced by construction (separate
  OS processes cannot share Python object memory at all, let alone race on it).
- Fail-closed (R2): `future.result()` re-raises worker exceptions the same way
  `ThreadPoolExecutor` does (pickled `RuntimeError`/`LookupError`, both are plain stdlib
  exceptions and pickle without issue) — no change needed to error handling shape, only the
  cancellation call (`executor.shutdown(cancel_futures=True)` instead of per-future `.cancel()`,
  since `ProcessPoolExecutor` supports the bulk form directly).

### CLI / config

- Drop the `ThreadPoolExecutor` code path entirely rather than keeping both — it has no use case
  now that it's measured to not help, and maintaining two parallel executors doubles the test
  matrix for no benefit. `--parallel`/`--n-workers` keep their existing meaning; `n_workers` now
  denotes worker *processes*.
- `FABRICA_FORCE_SERIAL=1` unchanged.

## Requirements delta (replaces R3, R8; adds R10-R12)

- **R3 (revised):** No `ArmMotionPlanner` or `arm_chain` instance is ever passed across a process
  boundary (`submit()` argument or return value) — confirmed unpicklable (sympy `lambdify`
  closures). Each worker process constructs its own via `_worker_init`. A regression here fails
  loudly (`PicklingError` at `submit()` time), not silently, so this is enforceable by T1 alone
  passing — no separate isolation instrumentation is needed the way T3 needed it for threads.
- **R8 (revised):** Per-worker-process startup (interpreter spawn + import + `arm_chain` +
  `ArmMotionPlanner` construction) measured at ~0.9-1.0s/worker; total overhead for `n_workers` in
  [2, 5] must stay under ~5s combined — budget check against the ≥2x wall-clock target (R7), not a
  hard gate.
- **R10 (new):** A worker process crash (segfault, OOM-kill, uncaught fatal error) must surface as
  a raised exception to the caller (`BrokenProcessPool` from `concurrent.futures.process`, which
  `ProcessPoolExecutor` raises on `future.result()` for any pending/future submission after a
  worker dies) — not a silent hang or a partial `motion.pkl` write. This is a new failure mode
  threads didn't have; the fail-closed check (R2) must be verified against it directly (T8 below).
- **R11 (new):** No object passed to `submit()` (either as an argument or, indirectly, anything
  reachable from `patch_kwargs`) may be unpicklable. Since this is a "renders as a `PicklingError`
  at submission time" failure and not silently-wrong-output, it's cheap to catch — no additional
  guard code is required, but T1 must actually exercise the `--parallel` path (not just import it)
  to catch a regression here before it reaches a hardware run.
- **R12 (new):** `spawn` (not the platform-default `fork` on Linux) is used explicitly via
  `multiprocessing.get_context('spawn')`. Reason: `fork`-ing a process that has already loaded
  `trimesh`/`python-fcl` (C extension with its own internal state) and `sympy`-compiled code is a
  known class of hazard on some platforms/library-version combinations (the child inherits
  possibly-inconsistent native state, e.g. after a native library has spawned internal threads);
  `spawn` sidesteps this by starting each worker from a clean interpreter, at the ~0.6s import-cost
  measured above. This trades a small, fixed per-worker cost for eliminating a whole class of
  hard-to-reproduce hangs/crashes — worth it given this patcher's output feeds hardware execution.

## Test plan delta (replaces T3; adds T8)

- **T1-T2, T4-T7:** unchanged in intent, rerun against the multiprocess executor instead of the
  threaded one. T4 (performance) is the one that actually validates this revision was worth doing
  — expect real numbers in the 2-4x range now that the GIL is out of the picture, but measure,
  don't assume.
- **T3 (replaced):** the thread/process-isolation instrumentation is unnecessary for correctness
  (separate OS processes can't share the collision-manager state by construction) but keep a cheap
  static check: before wiring `--parallel` into any production script, run once with
  `n_workers=2` and confirm via `ps`/logging that two distinct PIDs actually did the work (catches
  a `mp_context`/pool-configuration mistake that silently falls back to serial-in-one-process).
- **T8 (new) — worker crash / fail-closed:** kill one worker process mid-task (e.g.
  `os.kill(worker_pid, signal.SIGKILL)` from a test harness once a pickup's IK progress log line
  appears) and assert: the run raises (surfacing `BrokenProcessPool` or equivalent), no
  `motion.pkl`/`correction_report.json` is written to `--out-dir`, and the process exits non-zero.
  Verifies R10.

## Updated risk register

| Risk | Mitigation | Status |
|------|-----------|--------|
| GIL blocks real speedup (threading) | Switched to `ProcessPoolExecutor` | Resolved by this revision |
| `arm_chain`/`ArmMotionPlanner` unpicklable | Each worker process builds its own via pool `initializer`, never receives one | Resolved by design (confirmed empirically) |
| `fork`-after-native-extension-load hazards | Explicit `spawn` context | Resolved by design |
| Worker process crash mid-task | `BrokenProcessPool` surfaces as an exception; T8 verifies fail-closed | Planned |
| Per-worker startup cost erodes the speedup | Measured ~1s/worker vs. 15-100s/pickup; budget check in R8 | Measured, low risk |
| RRT-Connect's unseeded `random.random()` (`rrt_connect.py:26`) makes blend paths vary run-to-run | Fixed 2026-09-14: `_blend_lift_to_continuation` now wraps its `plan_path_with_grasp` call in `_global_rng_frozen(1_000_000 * seed + target_idx)` (the same save/seed/restore helper `motion_plan_arm.py` already used for its own STOMP re-plan attempts), freezing the global `random`/`np.random` streams that `rrt_connect.random_swap`/`smooth_path`/`sample_joint_angles_active` draw from. Verified: two serial runs now produce byte-identical `motion.pkl`; a serial run vs. `--parallel --n-workers 4` run produce identical decoded content and an identical `correction_report.json` (see T1 note on why raw file SHA256 still isn't the right cross-process check). Confirmed this does not measurably change runtime (part 4's blend stays ~60-65s seeded or not) -- reproducibility, not performance, was the fix. | Fixed |

## Files to modify (delta)

- `planning/patch_motion_for_fixture_correction.py`: replace `_process_pickups_parallel`
  (`ThreadPoolExecutor`) with `_process_pickups_multiprocess` (`ProcessPoolExecutor` + `spawn` +
  `_worker_init`/`_patch_single_pickup_worker`); remove the now-unused `ThreadPoolExecutor`/
  `as_completed` thread-specific plumbing (keep `as_completed`, used by both); update module
  docstring's PARALLELIZATION section to describe the process-based design in place of the
  threading one.
- `docs/PARALLELIZATION_PLAN.md`: this revision.
- No change needed to Phase 1 (`_patch_single_pickup`, `_reassemble_results`) or the CLI flag
  surface (`--parallel`, `--n-workers`, `FABRICA_FORCE_SERIAL`).
