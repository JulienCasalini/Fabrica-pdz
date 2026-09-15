# Corrected-plan MoveIt auto-accept, candidate reuse, and progress logging — 2026-09-14

## Starting point

Running:

```bash
scripts/live_fixture_relocation/03_corrected_plan.sh \
  --plan plumbers_block_new_3 --gripper --yield
```

had three problems:

1. **`[2/6]` MoveIt/RViz review blocked on operator input.** `review_fixture_pickup_ik.py`
   called `input('Accept this goal? [y]es / [n]ext candidate: ')` for every ranked IK
   candidate at every pickup, with no way to run the pipeline unattended.
2. **`[6/6]` silently re-derived the plan it played.** The ROS wrapper
   (`~/franka_ros2_ws/.../tools/run_corrected_plan.sh`) re-ran
   `planning.patch_motion_for_fixture_correction` from scratch into a fresh execution
   directory, but never passed the `--approved-candidates` file the `[2/6]` review had just
   produced. So the plan approved in RViz and the plan sent to the FRI executor could — and
   for un-reviewed pickups, did — contain different corrected-pickup IK configurations. This
   was already documented as an open finding in
   `docs/live_fixture_relocation_execution_order_and_ik_ranking.md` §23.1.
3. **Both `[3/6]` (the script's own patch) and `[6/6]` were slow with no feedback.** Every
   corrected pickup's IK target is resolved by searching up to 80 seeds x2 regularization
   passes (`pickup_ik_candidates` in `planning/patch_motion_for_fixture_correction.py`) —
   roughly 800 `scipy.optimize.least_squares` solves for a 5-pickup plan — and, worse, this
   full search ran even when an approved candidate already existed
   (`_resolve_pickup_q_least_motion` called `pickup_ik_candidates` again just to relocate the
   approved config in a freshly recomputed list). None of it printed anything until it
   finished, so a multi-minute step looked identical to a hang.

## Changes made

### 1. Default auto-accept for the MoveIt review

`planning/tools/review_fixture_pickup_ik.py`:

- Added `--interactive` (reviewer) / `INTERACTIVE_MOVEIT` env var
  (`scripts/live_fixture_relocation/_lib.sh`, `03_corrected_plan.sh`), default off.
- `decide()` now auto-accepts the first presentable (top-ranked) candidate per pickup unless
  `--interactive` is passed, in which case the old y/n prompt runs. The candidate is still
  planned and published to RViz either way — only the blocking prompt is gone by default.

### 2. Reuse approved candidates instead of recomputing them

`planning/patch_motion_for_fixture_correction.py`, `_resolve_pickup_q_least_motion`:

- When an `approved_q_active` is supplied, it no longer calls `pickup_ik_candidates` (the
  full seed search) to find a matching entry. It does a single FK check against the same
  tolerances `pickup_ik_candidates` uses (`position_error <= 1e-3` cm, `rotation_error <=
  1e-4`, in-bounds) and returns immediately — still fails closed (raises) if the approved
  config is stale/out-of-bounds under this invocation's correction.
- Dropped the now-unused `nominal_pickup_pose` parameter (was only used to feed the removed
  `pickup_ik_candidates` call) and its one call site.

### 3. Thread the approved-candidates file through to hardware execution

- `~/franka_ros2_ws/.../tools/run_corrected_plan.sh`: added an `APPROVED_CANDIDATES` env var;
  when set (and the file exists), it's forwarded as `--approved-candidates` to the wrapper's
  own patch invocation.
- `scripts/live_fixture_relocation/_lib.sh`, `frlr_run_corrected`: when `PREVIEW_MOVEIT=1`
  produced a review file, it's now exported as `APPROVED_CANDIDATES` before invoking
  `$ROS_RUN_CORRECTED_PLAN`. A pickup missing from the review file (e.g. a diagnostic
  `--pickup`-scoped review, or `--no-preview-moveit`) still falls back to the legacy 16-seed
  local search.

Net effect of 2 + 3: the ~800-solve search now runs once, during the `[2/6]` review (which
generates the ranked candidates in the first place); both the `[3/6]` script-local patch and
the `[6/6]` hardware-execution patch reuse that result with a cheap FK check, and the plan
that reaches the robot is now provably the one that was reviewed in RViz.

### 4. Progress logging

- `scripts/live_fixture_relocation/_lib.sh`: `frlr_say` now renders a text progress bar
  whenever a step message leads with `[i/N] ` — every step announcement in
  `01_left_hold_lockon.sh` / `02_right_move_lockon.sh` / `03_corrected_plan.sh` already does,
  so no call-site changes were needed.
- `planning/patch_motion_for_fixture_correction.py`: the 80-seed candidate search
  (`pickup_ik_candidates`) and the 16-seed legacy fallback
  (`_resolve_pickup_q_least_motion`) now print progress every `IK_PROGRESS_EVERY` (20) seeds
  — seed count, in-bounds/FK-valid counts, elapsed time, ETA — prefixed with which pickup is
  being searched (e.g. `hold:2 (pickup 1/5)`).
- `planning/tools/review_fixture_pickup_ik.py`: prints `[review] pickup i/N: <key>` before
  each pickup.
- `planning/tools/validate_corrected_fixture_plan.py` (the `[5/6]` offline FK validation):
  prints a line before and an `OK` line with error metrics after each pickup. This step's own
  compute cost is trivial (see below) — the logging is mostly to make that visible.

## Why `[5/6]` looked slow (it wasn't)

Investigated before making any change, since the request was "why is step 5 slow" — it
turned out not to be:

- `validate_corrected_fixture_plan.py` only runs forward kinematics over a handful of already
  -decided waypoints per pickup; there's no optimization loop in it.
- Measured import + chain-build cost in this env: numpy+scipy+trimesh ~0.27 s, `ikpy`-based
  chain module ~0.12 s, building both arm chains ~0.05 s. Sub-second total.
- What actually eats wall-clock time is `frlr_gate` at `_lib.sh` right after `[5/6]`'s
  announcement — the "PLAY the corrected plan on HARDWARE?" prompt — printed with no visual
  separator from step 5's own output, so a human reading/responding to it looks like part of
  step 5 in the log.

No code change was made for this (the finding is documented in the ik-review-quickstart
banner); the new per-pickup `[validate]` lines make the boundary between "step 5 ran and
finished" and "waiting on the operator" visible going forward.

## Verification

Ran directly against the real `plumbers_block_new_3` plan (`fabrica-kuka-pdz8` conda env, no
ROS/hardware needed — all NO MOTION):

- **Legacy path** (`python -m planning.patch_motion_for_fixture_correction` with no
  `--approved-candidates`): completed in ~2 min for all 5 pickups, each printing the new
  `legacy IK seed N/16 ...` progress line.
- **Review + reuse path**: ran `review_fixture_pickup_ik.py --pickup hold:2 --no-moveit`
  (auto-accept, no ROS) — printed `regularized IK seed 20/80 ... eta=0.5s` style progress and
  auto-accepted with `auto-accept (default; pass --interactive for a y/n prompt)`. Fed the
  resulting selection file back into the patcher via `--approved-candidates`: the `hold:2`
  pickup logged `reused approved candidate directly (no IK re-search; position_error=1.5e-12
  cm, rotation_error=0)` — confirms the fast path triggers and matches the reviewed
  configuration to machine precision. The other 4 (unreviewed) pickups correctly fell back to
  the legacy search.
- Ran `validate_corrected_fixture_plan.py` against that patched output: all 5 pickups printed
  `[validate] pickup i/5: ... OK` with sub-microsecond-cm error metrics, confirming step 5's
  own cost really is negligible.
- `frlr_say`'s progress-bar rendering was unit-tested standalone against `[0/5]`, `[3/6]`,
  `[6/6]`, and a plain (no-bracket) message — including an off-by-one in the initial
  `printf '%0.s#' $(seq 1 0)` approach (an empty `seq` still runs `printf`'s format once,
  producing a stray character at 0%/100%) — fixed with a `printf '%*s' N '' | tr ' ' '#'`
  zero-width-padding construction instead.
- All touched files pass `python3 -c "import ast; ast.parse(...)"` / `bash -n`.

Not run: the actual `[6/6]` hardware play step (needs the rig up) and `03_corrected_plan.sh`
end-to-end (needs terminals A-D). The next live run should watch for the
`reused approved candidate directly` log line at `[6/6]` to confirm the reuse actually
triggers there too (it exercises the same code path as the `[3/6]` test above, just invoked
through `run_corrected_plan.sh`'s `APPROVED_CANDIDATES` env var rather than directly).

## Files touched

- `planning/patch_motion_for_fixture_correction.py`
- `planning/tools/review_fixture_pickup_ik.py`
- `planning/tools/validate_corrected_fixture_plan.py`
- `scripts/live_fixture_relocation/_lib.sh`
- `scripts/live_fixture_relocation/03_corrected_plan.sh` (env-var doc comment only)
- `~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh`
  (separate repo/workspace, not under `Fabrica-pdz` version control)

## Docs updated

- `docs/live_fixture_relocation_ik_review_quickstart.md` — auto-accept default, `--interactive`
  / `INTERACTIVE_MOVEIT`, flags table, and the reviewed-plan-is-now-the-executed-plan note.
- `docs/live_fixture_relocation_execution_order_and_ik_ranking.md` — new superseded banner
  plus inline updates to §§16, 17, 19, 19.1, 20, 21, and finding 1 of §23 (all described the
  pre-fix behavior as current fact).

## Operational note

`run_corrected_plan.sh` lives in the `franka_ros2_ws` workspace, a separate git repo from
`Fabrica-pdz`. It is not covered by this repo's version control or CI — track that change
separately (or copy the diff into that repo's own history) so it isn't lost on a workspace
rebuild/reclone.
