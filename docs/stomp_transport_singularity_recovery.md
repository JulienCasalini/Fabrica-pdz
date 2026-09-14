# Transport-trajectory singularity recovery

Post-processing pass that keeps the KUKA's **free-space transport** trajectories
away from arm singularities without making them longer or breaking their
collision-free guarantee. Off by default at the planner layer; enabled for real
runs from `run_motion_plan.py`.

- **Plan / rationale / conditioning survey:** [`stomp_transport_optimization_plan.md`](stomp_transport_optimization_plan.md)
- **How to run it:** [`stomp_transport_singularity_recovery_quickstart.md`](stomp_transport_singularity_recovery_quickstart.md)
- This file: what it does, how the pieces fit, and what to expect.

---

## 1. Problem

The iiwa transport paths produced by RRT-Connect sometimes pass through deeply
near-singular configurations — on `cooling_manifold` one carry-part-6 segment
dipped to `min inv_condition ≈ 0.0001` (essentially at a singularity). Bad
conditioning there means large joint rates for small Cartesian motion, poor
disturbance rejection, and brittle execution. The seed is collision-free and
feasible; it is just badly conditioned, and often also much longer than it needs
to be.

## 2. Scope

**In:** `task == 'transport'` segments only — both "carry a part"
(`plan_path_with_grasp`) and "empty" (`plan_path`) — and only the free-space
portion **between the fixed, retract-adjusted endpoints**
`q_start_active` / `q_goal_active`.

**Out:** `switch` and `assembly` (straight-line insertion) segments; the
Cartesian retract jogs; **the segment endpoints themselves** (shared boundary
conditions with the adjacent segments and with grasp / park-pose IK — every
stage preserves them exactly); grasp poses, IK-branch choice, sequence, holder
assignment.

**KUKA only.** On any other arm, or when `pinocchio` is not importable, the
manipulability metric is `None` and the whole pass is a silent no-op.

## 3. Pipeline

`ArmMotionPlanner.recover_transport_path(...)`, invoked once per transport
segment from `plan_path_with_grasp` right after the smoothed-vs-raw waypoint
path is chosen and **before** `interpolate_arm_path`.

```
seed path (between fixed endpoints)
        │
        ▼
┌──────────────────────────────────────────────────────────────────────┐
│ near-singular gate  (metric on the densely interpolated seed)         │
│  • min inv_condition ≥ STOMP_NEAR_SINGULAR_KAPPA   → keep seed        │
│      skip_reason = "not_near_singular"                                 │
│  • min sigma_min ≥ STOMP_SIGMA_TARGET  (flagged but no real collapse) │
│      → keep seed,  skip_reason = "no_sigma_collapse"                   │
└──────────────────────────────────────────────────────────────────────┘
        │  gate_tripped = True, real sigma_min dip
        ▼
┌──────────────────────────────────────────────────────────────────────┐
│ stage 1 — singularity-aware RRT-Connect re-plan                       │
│  runs only if  min sigma_min < STOMP_SIGMA_HARD_MIN                   │
│  collision_fn_sing(q) = collision_fn_validate(q)                      │
│                      OR metric.sigma_min(q) < STOMP_SIGMA_HARD_MIN    │
│  up to STOMP_REPLAN_SEEDS deterministic attempts, each inside         │
│  _global_rng_frozen(seed); rrt_connect + smooth_path, same fixed      │
│  endpoints. Keep an attempt only if its min sigma_min beats the       │
│  seed's by ≥ STOMP_REPLAN_MIN_GAIN×; stop early once it clears        │
│  STOMP_SIGMA_HARD_MIN. This stage *can* change homotopy class.        │
└──────────────────────────────────────────────────────────────────────┘
        │  working = best of {seed, re-plan}
        ▼
┌──────────────────────────────────────────────────────────────────────┐
│ stage 2 — STOMP polish  (planning/path/stomp.py)                      │
│  resample `working` to STOMP_N_TIMESTEPS (endpoints pinned), run      │
│  stomp_optimize with a private RNG and the per-state cost of §4.      │
│  Local covariance-shaped smoothing — the polish layer, not the        │
│  escape mechanism.                                                    │
└──────────────────────────────────────────────────────────────────────┘
        │  candidates = {stomp output, working} (+ seed as the floor)
        ▼
┌──────────────────────────────────────────────────────────────────────┐
│ stage 3 — acceptance                                                  │
│  densify each candidate at `max_speed`; reject any that collides      │
│  under the unmodified collision_fn_validate. Of what survives, take   │
│  the highest min sigma_min that also                                  │
│   • strictly beats the seed's min sigma_min, and                     │
│   • is ≤ (1 + STOMP_LEN_TOL) × the seed's workspace length, and       │
│   • (re-plan only) clears STOMP_REPLAN_MIN_GAIN× the seed.            │
│  Nothing qualifies → return the seed verbatim.                        │
└──────────────────────────────────────────────────────────────────────┘
        │
        ▼
(accepted_path, changed, stats)   — endpoints byte-identical to the seed
```

One wall-clock budget, `STOMP_SEGMENT_MAX_SECONDS`, covers the whole recovery
(all re-plan attempts + STOMP). On timeout the best accepted-so-far is used,
else the seed.

## 4. STOMP per-state cost

`_make_stomp_cost_state_fn` closes over the **raw** `collision_fn` (kwarg-capable,
not one of the pre-bound lambdas) and the workspace `distance_fn`. For each
state `q` on the trajectory:

| term | value |
|------|-------|
| exact collision | `+ STOMP_C_COLLISION` if `collision_fn(q, buffered=False, move_ground_buffer=False)` |
| buffer proximity | else `+ STOMP_C_BUFFER` if `collision_fn(q, buffered=True)` |
| singularity hinge | `+ STOMP_W_SINGULARITY · max(0, STOMP_SIGMA_TARGET − metric.sigma_min(q))²` |
| joint limits | `+ STOMP_C_LIMIT · Σ relu(lower − q) + relu(q − upper)` |
| length | `+ STOMP_W_LENGTH · lᵢ`, `lᵢ = ½(d(qᵢ₋₁,qᵢ) + d(qᵢ,qᵢ₊₁))`, one-sided at the ends |

Collision stays entirely on the existing trimesh / `python-fcl` `collision_fn`
(the single source of truth for `validate_assembly_motion.py`). Only kinematics
and the Jacobian come from pinocchio.

## 5. Components

| File | Role |
|------|------|
| `planning/robot/manipulability.py` | `ManipulabilityMetric` — one pinocchio model per arm (move / hold), no geometry. `jacobian` (6×7, `LOCAL_WORLD_ALIGNED`), `scaled_jacobian` (translational rows ÷ `STOMP_CHAR_LENGTH_M`), `sigma_min` / `sigma_max` / `inv_condition` / `yoshikawa`, `*_path` batch helpers. Import-time FK-parity self-check vs the ikpy chain (asserts < 1e-6 m; caught a wrong frame / joint order loudly). `try_build_metric(arm_type)` → metric or `None`. |
| `planning/path/stomp.py` | Pure-NumPy `stomp_optimize(theta0, cost_state_fn, noise_stddev, rng, …) -> (theta_best, info)` and `resample_path`. No robot knowledge. Endpoint-clamped 2nd-difference smoothness operator; PSD-singular covariance so endpoint noise is exactly zero; cost-weighted update projected by `M`; best-so-far tracking; `‖dθ‖` / wall-clock stop. |
| `planning/robot/motion_plan_arm.py` | `_global_rng_frozen` ctx mgr; `ArmMotionPlanner._metric` (via `try_build_metric`); `recover_transport_path` (gate + re-plan + polish + acceptance); `_make_stomp_cost_state_fn`. `optimize_singularity` / `optimize_rng` kwargs on `plan_path_with_grasp` and `plan_path` (default `False`); `plan_path_switch` never passes them. `self._last_recovery_stats` holds the last segment's stats dict. |
| `planning/run_motion_plan.py` | `--optimize-singularity {auto,on,off}` (`auto` = `config.STOMP_ENABLED`); per-segment private `np.random.default_rng(1_000_000·seed + command_index)`; writes `stats.json['transport_recovery']`. |
| `planning/run_motion_plan_reliable.py` | Same flag, threaded through to `run_motion_plan`. Seed-retry / backup-restore and the dense `validate_assembly_motion.py` gate are unchanged. |
| `planning/config.py` | `STOMP_*` constants (§7). |
| `planning/tests/` | `test_manipulability.py`, `test_stomp.py`, `test_recover_transport.py` — plain scripts, `python -m planning.tests.<name>`. |

## 6. Determinism

- **STOMP** draws only from the private `np.random.Generator` passed in
  (`1_000_000·seed + command_index`), never the global `np.random` / `random`.
- **RRT re-plan**: `rrt_connect` / `sample_fn` / `smooth_path` use the *global*
  RNGs. Each attempt runs inside `_global_rng_frozen(s)`, which saves
  `np.random.get_state()` / `random.getstate()`, seeds both to `s`, and restores
  both on exit. `s` is derived from the private Generator, so it is reproducible
  without perturbing the global stream.
- **Result** (measured — one `off` + two `on` runs of `cooling_manifold`):
  every non-flagged segment is **bit-identical** across all three. A recovered
  segment varies ~1 % in sample count between two `on` runs (`rrt_connect`'s
  pre-existing wall-clock `max_time` cutoffs landing on a different iteration
  under different CPU load) but is functionally identical — same accepted stage,
  same `min sigma_min` gain to 4 dp. The guarantee for a recovered segment is
  the dense-validation gate, not bit-identity.

## 7. Configuration (`planning/config.py`)

| constant | default | meaning |
|----------|--------:|---------|
| `STOMP_ENABLED` | `True` | master switch behind `--optimize-singularity auto` |
| `STOMP_N_TIMESTEPS` | `50` | rows the working path is resampled to for STOMP |
| `STOMP_N_ROLLOUTS` | `16` | noisy rollouts per STOMP iteration |
| `STOMP_N_ITERATIONS` | `40` | hard iteration cap (wall-clock usually binds first) |
| `STOMP_SEGMENT_MAX_SECONDS` | `45.0` | one budget for the whole recovery of a segment |
| `STOMP_NOISE_STDDEV` | `0.08` | rad; STOMP exploration noise (scalar or 7-vector) |
| `STOMP_LAMBDA` | `0.02` | softmax temperature for cost-weighted averaging |
| `STOMP_CONVERGENCE_TOL` | `1e-4` | stop when `‖dθ‖` falls below this |
| `STOMP_W_SINGULARITY` | `50.0` | weight on the manipulability hinge |
| `STOMP_W_LENGTH` | `1.0` | weight on the local length term |
| `STOMP_C_COLLISION` | `1e4` | exact-collision penalty |
| `STOMP_C_BUFFER` | `5e1` | buffer-proximity penalty |
| `STOMP_C_LIMIT` | `1e4` | joint-limit violation penalty (rad, summed) |
| `STOMP_SIGMA_TARGET` | `0.06` | hinge target **and** the gate's "real collapse" cutoff (flagged but `sigma_min ≥` this → `skip_reason="no_sigma_collapse"`) |
| `STOMP_NEAR_SINGULAR_KAPPA` | `0.05` | gate: recovery runs only if seed `min inv_condition <` this |
| `STOMP_SIGMA_HARD_MIN` | `0.04` | scaled `sigma_min` the re-plan treats as an obstacle; also its "target met" level |
| `STOMP_REPLAN_SEEDS` | `2` | max singularity-aware RRT attempts (first to clear wins) |
| `STOMP_REPLAN_MIN_GAIN` | `1.5` | keep a re-plan only if it multiplies the seed's `min sigma_min` by ≥ this |
| `STOMP_LEN_TOL` | `0.10` | max fractional workspace-length increase still accepted |
| `STOMP_CHAR_LENGTH_M` | `0.5` | Jacobian translational-row scaling (m) |

The thresholds are seeded from the finite-difference ikpy survey in
[Appendix A of the plan](stomp_transport_optimization_plan.md); the raw
pinocchio metric is logged for **every** transport segment (see `stats.json`)
so they can be recalibrated from real sweeps.

## 8. `stats.json['transport_recovery']`

```jsonc
{
  "enabled": true,
  "n_flagged": 1,          // segments whose gate tripped
  "n_accepted": 1,         // of those, ones where a better path was accepted
  "segments": [
    {
      "command_index": 19, "motion_type": "move", "active_part": "6",
      "gate_tripped": true,
      "skip_reason": null,           // or "not_near_singular" / "no_sigma_collapse"
      "replan_attempts": 1,
      "accepted_stage": "replan",    // "none" | "replan" | "stomp"
      "seed_min_inv_condition": 0.0127, "final_min_inv_condition": 0.1226,
      "seed_min_sigma_min":   0.0276, "final_min_sigma_min":   0.2819,
      "seed_len_ws": 97.5, "final_len_ws": 41.7,
      "seed_len_js": 10.6, "final_len_js":  5.1,
      "wall_time": 48.5,
      "stomp": { "iterations": 13, "timed_out": true, "seed_cost": …, "best_cost": …, "cost_history": [ … ] }
    }
    // … one entry per transport segment, flagged or not
  ]
}
```

## 9. Results (regression sweep, both assemblies × seeds 0–4, recovery ON)

**All 10 plans pass dense `validate_assembly_motion.py` — no regressions.**

| assembly | flagged / plan | recovered / plan | recovery wall / plan |
|----------|---------------:|-----------------:|---------------------:|
| `cooling_manifold` | 1 | 1 | ~50 s |
| `plumbers_block` | 3–4 | 0–1 | ~1 s (no real dip) / ~48 s (cid 31) |

7 recovered segments across the sweep, every one a genuine deep dip:

| segment | `min inv_condition` | `min sigma_min` (scaled) | workspace length | stage |
|---------|---------------------|--------------------------|------------------|-------|
| `cooling_manifold` cid 19 (part 6) | 0.0001–0.013 → 0.123 | 0.0001–0.028 → 0.282 | 97–203 → 30–78 | replan / stomp |
| `cooling_manifold` cid 55 (part 3) | 0.009 → 0.168 | 0.019 → 0.372 | 171 → 23 | stomp |
| `plumbers_block` cid 31 (part 4) | 0.0000–0.017 → 0.133 | 0.0001–0.039 → 0.300 | 81–107 → 13–14 | replan / stomp |

Every fix clears ≥ 7 × `STOMP_SIGMA_HARD_MIN` and is substantially shorter (the
re-plan finds a better homotopy class). One `rrt_connect` attempt sufficed every
time; `STOMP_REPLAN_SEEDS = 2` was never exhausted. STOMP polish is accepted
over the re-plan on `cooling_manifold` s1–s4, so it is doing useful work once it
has a good path to refine.

## 10. Limitations

- **Best-effort, not a guarantee.** If every route between the fixed endpoints
  that clears `STOMP_SIGMA_HARD_MIN` also collides, all re-plan seeds fail and
  the singular seed is returned (`accepted_stage = "none"`). That is the correct
  conservative outcome. Seen on `plumbers_block` s0/s1/s3.
- **Endpoint-limited segments can't be helped.** No interior optimisation raises
  a segment's minimum above its own fixed endpoint's conditioning. The
  `no_sigma_collapse` skip covers the common case (`plumbers_block` cid 5/7/10).
- `resample_path(working, STOMP_N_TIMESTEPS)` can corner-cut a long
  collision-free re-plan down to 50 waypoints and clip a collision; acceptance
  catches it and falls back to `replan`. A finer STOMP seed resample would
  avoid the wasted polish pass.
- STOMP almost always terminates on `STOMP_SEGMENT_MAX_SECONDS`, not
  convergence (≈ 2 s / iteration: 16 rollouts × 50 states × collision + SVD +
  FK). Total per flagged segment ≈ 45–55 s.

## 11. Testing

```bash
python -m planning.tests.test_manipulability     # pinocchio FK parity, sigma_min collapse, base-yaw invariance
python -m planning.tests.test_stomp              # cost decreases, endpoints fixed, determinism, joint-limit clip
python -m planning.tests.test_recover_transport  # gate skip, routes around a synthetic dip, global RNG untouched
```

Integration: `run_motion_plan.py … --optimize-singularity off` reproduces the
prior `motion.pkl` byte-for-byte; `… on` changes only the flagged segments and
still passes `validate_assembly_motion.py`.
