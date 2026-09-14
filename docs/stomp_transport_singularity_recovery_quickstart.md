# Quickstart: transport-trajectory singularity recovery

Turn the free-space **transport** paths away from arm singularities during
motion planning. Off changes nothing; on re-plans / polishes only the
transport segments whose seed is genuinely near-singular, keeps the endpoints
byte-identical, and never accepts a path that collides or grows more than
`STOMP_LEN_TOL`.

How it works: [`stomp_transport_singularity_recovery.md`](stomp_transport_singularity_recovery.md).
Design + conditioning survey: [`stomp_transport_optimization_plan.md`](stomp_transport_optimization_plan.md).

## TL;DR

```bash
cd ~/Fabrica-pdz
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8

# one-time: pinocchio (the `pin` install transiently bumps numpy — re-pin it)
python -m pip install pin
python -m pip install "numpy==1.26.4"
python -c "import pinocchio; print(pinocchio.__version__)"     # 4.1.0

# it is ON by default (config.STOMP_ENABLED = True). Just plan as usual:
python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/cooling_manifold \
  --log-dir logs/kuka_pdz8_cm_aruco/cooling_manifold_aruco_2 \
  --optimized --seeds 0,1,2,3,4

# inspect what it did
python -c "import json; print(json.dumps(json.load(open(
  'logs/kuka_pdz8_cm_aruco/cooling_manifold_aruco_2/stats.json'))['transport_recovery'], indent=2))"
```

## The flag

`--optimize-singularity {auto,on,off}` on **both** `run_motion_plan.py` and
`run_motion_plan_reliable.py`:

| value | effect |
|-------|--------|
| `auto` (default) | follow `config.STOMP_ENABLED` (currently `True`) |
| `on` | force recovery on |
| `off` | force recovery off — `plan_path*` behaves exactly as before, `motion.pkl` is bit-identical to a pre-feature run |

```bash
# force off (e.g. to A/B a plan)
python planning/run_motion_plan.py --assembly-dir assets/fabrica/plumbers_block \
  --log-dir <plan_dir> --optimized --seed 0 --optimize-singularity off

# force on with per-segment verbose logging
python planning/run_motion_plan.py --assembly-dir assets/fabrica/plumbers_block \
  --log-dir <plan_dir> --optimized --seed 0 --optimize-singularity on --verbose
```

To disable globally, set `STOMP_ENABLED = False` in `planning/config.py`.

## Reading `stats.json['transport_recovery']`

```jsonc
{
  "enabled": true,
  "n_flagged": 1,        // gate tripped
  "n_accepted": 1,       // a better path was accepted
  "segments": [ { …one entry per transport segment… } ]
}
```

Per-segment fields that matter:

| field | read it as |
|-------|-----------|
| `gate_tripped` | seed's `min inv_condition` fell below `STOMP_NEAR_SINGULAR_KAPPA` |
| `skip_reason` | `null` = processed; `"not_near_singular"` = gate not tripped; `"no_sigma_collapse"` = flagged but `sigma_min` never actually collapsed (endpoint-limited / chronically mediocre — nothing to fix) |
| `accepted_stage` | `"none"` (seed kept) / `"replan"` / `"stomp"` |
| `replan_attempts` | 0 = re-plan stage never ran; 1–2 = singularity-aware RRT attempts used |
| `seed_min_sigma_min` → `final_min_sigma_min` | the conditioning gain (scaled `sigma_min`) |
| `seed_len_ws` → `final_len_ws` | workspace path length before/after |
| `wall_time` | seconds spent on this segment's recovery |
| `stomp` | STOMP sub-report (`iterations`, `timed_out`, `cost_history`) or `null` |

`accepted_stage == "none"` with `replan_attempts > 0` is the **correct
conservative outcome** when no better homotopy exists that also stays
collision-free — the singular seed is kept and still passes dense validation.

## Expected behaviour

- **Most transport segments are untouched.** On the reference plans 1 of 15
  (`cooling_manifold`) / 0–1 of 11 (`plumbers_block`) segments are recovered per
  seed.
- A recovered segment: `min inv_condition` lifted from ~0.0001–0.017 to
  ~0.12–0.17, usually much **shorter** (better homotopy class), endpoints
  unchanged.
- Cost: ~45–55 s per genuinely-flagged segment. Segments skipped via
  `no_sigma_collapse` cost ~0.
- `validate_assembly_motion.py` still gates every plan; recovery never bypasses
  it.

## Tuning

All knobs are in `planning/config.py` under the `STOMP_*` block (table in the
reference doc §7). The two that decide **what gets recovered**:

| symptom | knob |
|---------|------|
| a mildly-low segment you don't care about keeps getting flagged | raise `STOMP_NEAR_SINGULAR_KAPPA` (gate) or `STOMP_SIGMA_TARGET` (the `no_sigma_collapse` cutoff) |
| a genuinely near-singular segment is *not* flagged | lower `STOMP_NEAR_SINGULAR_KAPPA` |
| re-plans are kept that barely improve conditioning | raise `STOMP_REPLAN_MIN_GAIN` |
| recovery too slow | lower `STOMP_SEGMENT_MAX_SECONDS`, `STOMP_N_ROLLOUTS`, or `STOMP_N_ITERATIONS` |

The raw pinocchio `min inv_condition` / `min sigma_min` are logged for **every**
transport segment (flagged or not) — run a sweep, look at the distribution in
each plan's `stats.json`, then set the gate.

## Tests

```bash
python -m planning.tests.test_manipulability
python -m planning.tests.test_stomp
python -m planning.tests.test_recover_transport
```

## Notes / gotchas

- **KUKA only.** Other arms, or a missing `pinocchio`, → the metric is `None`
  and recovery is a silent no-op (planning proceeds normally).
- **Do not `source /opt/ros/humble`** before planning — it shadows the env's
  numpy/scipy and the `pin` wheel.
- **`pin` via conda-forge is the wrong choice** for `fabrica-kuka-pdz8`: it
  drags a conda numpy/eigenpy stack that collides with the pip-pinned
  `numpy==1.26.4`. Use the pip `pin` wheel and re-pin numpy afterwards (the
  cmeel-boost "requires numpy>=2.0" warning is harmless; pinocchio 4.1.0 runs
  fine on numpy 1.26.4). `environment-kuka-pdz8.yml` already pins `pin==4.1.0`.
- **Determinism:** non-recovered segments are bit-identical run to run; a
  recovered segment can vary ~1 % in sample count (RRT wall-clock
  non-determinism) but not in conditioning. The dense-validation gate is the
  guarantee, not `motion.pkl` bit-identity.
