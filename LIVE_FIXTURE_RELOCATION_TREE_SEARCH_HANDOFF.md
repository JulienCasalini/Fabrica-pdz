# Live fixture relocation: tree-search and parallelism handoff

Date: 2026-09-14

## Current conclusion

`_blend_lift_to_continuation()` is independently solvable for every pickup.  Its
start configuration is derived from that pickup's corrected lift and its goal is
read from the immutable, original `paths_orig` continuation.  Corrected results
are only written later during `_reassemble_results()`.  Therefore no blend reads
another pickup's corrected path and spawned per-pickup processes are valid.

The expensive part is `ArmMotionPlanner.plan_path_with_grasp()` between those
two endpoints.  It uses RRT-Connect, then smoothing and, when enabled, STOMP.
The planner is collision/FK heavy and the present Python/FCL path holds the GIL,
so processes—not threads—are needed for true concurrent pickup planning.

## Why multiprocessing alone has a hard limit

The process pool's wall-clock time is bounded below by its slowest pickup plus
serial/setup work.  In the observed workload, several blends took about 7–9 s
while one took about 60–70 s.  The short jobs overlap, but they cannot reduce
that straggler's latency.  Its behavior is local to its own start/goal pair and
can also vary with RRT sampling seed.

RRT-Connect here does *not* rewire nodes; rewiring is an RRT* feature.  A long
run instead means repeated tree expansion/connection attempts, dense collision
checking, and potentially costly smoothing/STOMP work.

## Tree-search assessment

RRT-Connect remains the appropriate default for a one-shot feasible bridge.
Replacing it with RRT*, Informed RRT*, BIT*, or a per-query PRM is unlikely to
improve first-path latency because they add optimisation or roadmap overhead.

A bare `scipy.spatial.cKDTree` is not an exact replacement for nearest-neighbor
selection.  The live metric calls FK and compares TCP plus link workspace
positions, rather than Euclidean joint vectors.  A joint-space KD-tree changes
the selected nearest node.  Also, the repository's existing `KDNeighbors`
rebuilds the tree on every insertion, which is unsuitable for an incremental
RRT.

The best low-risk nearest-neighbor change, if profiling supports it, is to cache
the FK link/TCP feature for each inserted tree node, calculate the target FK
once per query, and retain the current exact workspace-distance ranking.  The
current linear scan recomputes FK for both sides of every candidate comparison.

## Recommended work order

1. Instrument each blend: RRT wall time, smoothing/STOMP wall time, maximum
   nodes per tree, nearest-neighbor/FK time, collision-check count and time.
2. Before RRT, try the existing dense collision-checked direct joint path.  A
   successful direct bridge completely avoids random search.
3. Use an explicit per-blend budget and record a reproducible RRT seed for each
   run, retaining the existing safety validation.
4. If nearest-neighbor time is material, implement exact cached-FK features.
5. If the remaining issue is seed-dependent tail latency, after direct-path
   failure launch a bounded pair of independently seeded RRT attempts for the
   straggler in separate processes; accept the first fully validated result and
   cancel the other attempt.  This should be opt-in/bounded so it does not
   oversubscribe the machine when all pickup workers are busy.

## Decision rule

Do not prioritise KD-tree work based only on total `blend_s`; it currently
combines tree search, collision/FK, smoothing, and possibly STOMP.  Use the
instrumentation to establish the nearest-neighbor fraction first.  Per-pickup
multiprocessing improves throughput; direct-path and tail-focused work are
needed to reduce the slowest pickup's latency.
