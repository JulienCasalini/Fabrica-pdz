# Fixture patcher parallelization: threading measured ineffective, pivot to multiprocessing — 2026-09-14

Session goal: parallelize `patch_motion_for_fixture_correction()` (target: ~114s -> ~40s) per
`docs/PARALLELIZATION_PLAN.md`. Refined that plan against the current codebase, implemented and
hardware-data-tested a `ThreadPoolExecutor` version, found it does not deliver speedup, root-caused
why, and wrote a multiprocessing replacement design (`docs/PARALLELIZATION_PLAN.md` "Revision 2").
**Not yet implemented** — Revision 2 is a design only, pending review/go-ahead.

## State of the repo right now

- `planning/patch_motion_for_fixture_correction.py` — **modified, uncommitted**. Contains a working
  Phase 1 extraction (`_patch_single_pickup`, `_reassemble_results`, `_process_pickups_serial`) plus
  a `ThreadPoolExecutor`-based Phase 2 (`_process_pickups_parallel`, `_use_parallel`), `--parallel`/
  `--n-workers` CLI flags, `FABRICA_FORCE_SERIAL=1` override, and per-stage timing
  (`ik_s`/`hover_s`/`descent_s`/`lift_transform_s`/`blend_s`) in each pickup's result + a summary
  print in `_process_pickups_parallel`. This is **correct but does not speed anything up** — see
  below. Safe to leave as-is (default behavior unchanged; `--parallel` is opt-in) or to revert;
  Revision 2 replaces only the executor, reusing `_patch_single_pickup`/`_reassemble_results`
  unchanged.
- `planning/patch_motion_parallel.py` — **deleted**. It was an untracked, stale draft that predated
  the current serial implementation (imported a function, `_apply_transformation_to_path`, that no
  longer exists; missing the RRT-Connect+STOMP lift-to-continuation blend step entirely). Do not
  resurrect it.
- `docs/PARALLELIZATION_PLAN.md` — rewritten. Top banner explains the threading-doesn't-work finding
  and points at the "Revision 2" section (bottom of file) for the multiprocessing design. Everything
  above that banner (Phase 1 extraction, requirements R1-R6, T1/T2/T4-T7 test plan) is still valid
  and reused by Revision 2 unchanged.

## What was found

### 1. The original plan's thread-safety assumption was wrong (now fixed)

`ArmMotionPlanner` (`planning/robot/motion_plan_arm.py`) owns persistent, mutable
`trimesh.CollisionManager` instances; every collision check does `set_transform()` then
`in_collision_*()` on those same objects (`get_fns()`'s `collision_fn` closure, the dominant-cost
path). The original plan assumed one `ArmMotionPlanner` could be shared read-mostly across move-
pickup threads with a lock added "if needed" — that's wrong: it's a check-then-use race on the
primary hot path, and a lock there would serialize ~85s of the ~114s baseline (i.e. kill the
speedup). **Fix implemented:** each move pickup gets its own `ArmMotionPlanner`, never shared
across threads. Measured construction cost: ~0.25s/instance (warm process) — negligible.

### 2. Threading is correct but delivers ~zero speedup — root-caused

Tested against real hardware-derived data,
`logs/kuka_pdz8_cm_aruco/plumbers_block_new_3` (1 hold + 4 move pickups):

| Run | Wall-clock |
|---|---|
| Serial baseline | 108.7s |
| `--parallel --n-workers 1` | 105.1s |
| `--parallel --n-workers 4` | 110.3s - 123.2s (two runs) |

**Correctness held**: every deterministic report field (grasp/hover IK results, FK errors, motion
indices) matched bit-for-bit between serial and `--n-workers 4`. Only `blend_waypoint_count` and
the lift-path waypoints themselves varied — see item 4 below, this is pre-existing and expected,
not a bug.

**Performance did not hold.** Per-stage timing (added this session, see `timing` dict in
`_patch_single_pickup`'s return value) showed why: `_blend_lift_to_continuation` (RRT-Connect +
STOMP via `ArmMotionPlanner.plan_path_with_grasp`) is **~80% of per-pickup runtime**, and under
4-way thread contention one pickup's blend stage went from a ~20s serial-equivalent cost to **82s**
— summed move-pickup `total_s` across the 4-worker run was 256s of "work" for what's ~92s of work
serially. Threads made the dominant cost *slower*, not faster.

### 3. Root cause: nothing in the hot path releases the GIL

- `planning/path/rrt_connect.py` (`rrt_connect`, `birrt`, `extend_towards` in `primitives.py`) is
  pure-Python tree-search orchestration — confirmed by reading the source, no C imports beyond
  stdlib `random`/`time`.
- It calls into ikpy's sympy-`lambdify`-compiled FK (numpy under the hood, but on 4x4 matrices /
  6-7 element joint vectors — well under numpy's size threshold for releasing the GIL around a
  ufunc).
- It calls into `trimesh` -> `python-fcl` for collision checks. Checked the actual binding source
  (`fcl.pyx` in the `fabrica-kuka-pdz8` env's site-packages): **no `nogil` declarations anywhere**;
  `collide()` calls into the C++ FCL library while still holding the GIL.
- Net: every step of the hot loop — tree orchestration, FK, and collision check alike — holds the
  GIL the entire time. Functionally identical to pure Python for threading purposes, even though
  parts of it technically wrap C/C++ code. `ProcessPoolExecutor` (real OS processes, no shared GIL)
  is required for genuine parallelism here; `ThreadPoolExecutor` cannot help regardless of how
  carefully the Python-level code around it is isolated.

### 4. Pre-existing, unrelated finding: RRT-Connect path is non-deterministic run-to-run

`rrt_connect.py:26`, `random_swap()`, calls unseeded global `random.random()`. This explains why
`blend_waypoint_count` (and the exact lift waypoints) differ between separate process runs of
*identical* code/inputs/seed — confirmed by observing the *hold* pickup (never touched by the
parallelization change, same shared planner in both modes) differing between a serial run and a
`--n-workers 1` run. Per direct user confirmation: this is expected/acceptable — grasp/hover IK
results must be (and are, confirmed) deterministic given a fixed fixture transform, but the RRT
path connecting two configs is allowed to vary. Documented in `_patch_single_pickup`'s docstring.
**Not fixed, out of scope for this task** — flagging here in case it's ever mistaken for a
parallelization regression.

## The plan: multiprocessing (Revision 2 in `docs/PARALLELIZATION_PLAN.md`)

Not yet implemented. Key points (full detail, code sketch, and requirements/test deltas are in the
doc):

- Swap `ThreadPoolExecutor` for `ProcessPoolExecutor` with an explicit `multiprocessing.get_context
  ('spawn')` (not the Linux default `fork` — avoids fork-after-native-extension-load hazards with
  `trimesh`/`fcl`/`sympy`).
- **Confirmed empirically**: `arm_chain` is not picklable (`PicklingError` on sympy `lambdify`
  closures) — same for `ArmMotionPlanner`. Each worker *process* must build its own via a pool
  `initializer` (`_worker_init`), not receive one from the parent. `_patch_single_pickup` itself is
  unchanged; a thin `_patch_single_pickup_worker` wrapper reads the process-global planner/chain set
  by `_worker_init`.
- Measured costs feeding the design: ~0.9-1.0s cold per-process construction (import + chain +
  planner), ~400KB pickled task payload (`paths`/`paths_orig`, not worth optimizing away), 16 cores
  available on this machine, Python 3.10.0 (`mp_context`/`cancel_futures` both available).
- New requirements R10 (worker-crash fail-closed via `BrokenProcessPool`), R11 (no unpicklable
  object reaches `submit()`), R12 (why `spawn`); new test T8 (kill a worker mid-task, assert
  fail-closed, no partial output).

### Libraries considered for speeding up the pure-Python loop itself (as an alternative/supplement
to multiprocessing) — user asked, answered inline, not yet acted on

- **Numba / Cython**: poor fit without a much larger rewrite — the hot loop calls back into opaque
  objects (sympy-`lambdify`'d FK closures, `fcl`'s Cython collision manager) that neither can JIT/
  compile through as-is.
- **PyPy**: same blocker in a different form — its JIT helps pure-Python loops a lot, but the whole
  C-extension stack here (`fcl`, `sympy`, `trimesh`, presumably others in the ROS/robotics stack)
  would need to be proven PyPy-compatible first; not a small undertaking.
- **`scipy.spatial.cKDTree`** (narrower, lower-risk, not yet investigated further): `extend_towards`
  in `planning/path/primitives.py` does `argmin(lambda n: distance_fn(n.config, target), tree)` —
  an O(n) linear rescan of the *entire* tree on every RRT extension, the classic RRT nearest-
  neighbor bottleneck, independent of the FK/collision cost. A KD-tree would cut this specific cost
  for large trees. Does not touch the thread/process question at all — orthogonal, could be layered
  on top of either serial or multiprocess execution. **Next step if pursued**: check actual tree
  sizes reached during `_blend_lift_to_continuation` runs (not yet measured) before deciding if it's
  worth the change — the timing breakdown so far doesn't isolate tree-bookkeeping cost from FK/
  collision cost within the `blend_s` figure.

## Next steps

1. Decide whether to implement Revision 2 (multiprocessing) now, or revert the threading code and
   leave the plan doc as a future reference.
2. If implementing: follow `docs/PARALLELIZATION_PLAN.md` Revision 2's design section directly —
   it's already validated against real measured costs and the picklability constraint, not just
   sketched.
3. If pursued, measure RRT tree sizes before deciding on the `cKDTree` nearest-neighbor optimization
   — it's additive to the multiprocessing work, not a substitute for it (it would only reduce the
   ~20% of `blend_s` that isn't already collision/FK-dominated, unmeasured how much that actually
   is).
4. Re-run the full T1 (serial/parallel equivalence) and T4 (perf benchmark) test plan once Revision
   2 lands — this session's numbers were captured against the threading version and won't carry
   over automatically.
