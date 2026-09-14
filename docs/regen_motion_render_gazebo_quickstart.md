# Quickstart: regenerate only the motion plan, render, and Gazebo assets

Use this when the assembly sequence, grasps, precedence graph **and the pickup
fixture** are all already in place in a plan dir and you only need to rebuild the
trajectory-side artifacts — e.g. after a change to the motion planner, or to try
fresh RRT seeds.

If you also need to reshape the fixture, use
[`aruco_pickup_fixture_quickstart.md`](aruco_pickup_fixture_quickstart.md)
(fixture + motion) or `REPRODUCE_KUKA_PDZ8.md` §5 (full pipeline) instead.

## TL;DR — the whole workflow

```bash
# --- setup ---
cd ~/Fabrica-pdz
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8

ASSEMBLY=plumbers_block                               # MUST match the plan; empty => KeyError (see §1 gotcha)
LOG_DIR=logs/kuka_pdz8_cm_aruco/plumbers_block_new_3  # the existing plan dir (already has grasps + fixture/)
ROOT=$(basename "$(dirname "$LOG_DIR")")              # log-root, e.g. kuka_pdz8_cm_aruco

# --- 1. motion plan -> motion.pkl, commands.pkl, validation.json ---
python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/$ASSEMBLY \
  --log-dir "$LOG_DIR" \
  --optimized --seeds 0,1,2,3,4

# --- 2. render -> traj.npy (+ optional MP4). needs a desktop OpenGL session ---
python rendering/render_motion_plan.py \
  --assembly-dir assets/fabrica/$ASSEMBLY \
  --log-dir     "$LOG_DIR"
#   or via the wrapper (--run = basename "$LOG_DIR"; omit it when that == "$ASSEMBLY"):
#   bash rendering/run_rendering_opengl.sh "$ROOT" "$ASSEMBLY" --run "$(basename "$LOG_DIR")"           # + records/opengl/$ROOT/<run>.mp4
#   bash rendering/run_rendering_opengl.sh "$ROOT" "$ASSEMBLY" --run "$(basename "$LOG_DIR")" --paused  # interactive viewer (Space play/pause, S/F slower/faster)

# --- 3. Gazebo spawn snapshot. ONLY if fixture/ changed or you repointed plan_selection.yaml ---
#     run from the lbr_dual_arm_pdz_bringup ROS 2 workspace, PLAN = the config/plan_<name> it already uses:
# PLAN=pb_aruco
# conda run -n fabrica-kuka-pdz8 python \
#   lbr_dual_arm_pdz_bringup/tools/generate_gz_assets.py \
#   --assembly "$ASSEMBLY" --fabrica-dir ~/Fabrica-pdz \
#   --log-dir  ~/Fabrica-pdz/"$LOG_DIR" \
#   --out-dir  lbr_dual_arm_pdz_bringup/config/plan_$PLAN
```

The rest of this doc explains each step, the failure modes, and when step 3 can
be skipped.

## What each step rebuilds

| Step | Command | Writes | Consumed by |
|---|---|---|---|
| 1. Motion plan | `planning/run_motion_plan_reliable.py` | `motion.pkl`, `commands.pkl`, `validation.json`, `stats.json` (`motion_plan_attempts`) | executor, viewer, validator, render |
| 2. Render / held-part cache | `rendering/render_motion_plan.py` | `traj.npy` (+ optional `records/opengl/**/*.mp4`) | ROS bringup `--visualize-held-parts` |
| 3. Gazebo spawn snapshot | `lbr_dual_arm_pdz_bringup/tools/generate_gz_assets.py` (separate ROS repo) | `config/plan_<name>/spawn_poses.json` + `models/**` | dual-arm Gazebo bringup |

Step 3 only reads `fixture/fixture.obj` + `fixture/pickup.json` + the part
meshes, so a planner-only re-plan that leaves `fixture/` byte-identical does
**not** invalidate the spawn snapshot — only `traj.npy` (step 2) has to be
rebuilt. Re-run step 3 when `fixture/` changed, or when you moved / renamed the
log dir that `plan_selection.yaml` points at.

## 0. Prerequisites

- Env:
  ```bash
  source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
  ```
- A plan dir `logs/<root>/<name>/` that already contains `precedence.pkl`,
  `contact.pkl`, `grasps.pkl`, `tree_opt.pkl`, `stats.json`, and a `fixture/`
  with `fixture.obj` + `pickup.json`. (`REPRODUCE_KUKA_PDZ8.md` §7 lists the four
  shipped/ArUco plan dirs; §6 and the ArUco quickstart §1 create new ones.)

## 1. Regenerate the motion plan

```bash
ASSEMBLY=plumbers_block                                   # MUST be set - see the gotcha below
LOG_DIR=logs/kuka_pdz8_cm_aruco/plumbers_block_new_3      # the existing plan dir

python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/$ASSEMBLY \
  --log-dir "$LOG_DIR" \
  --optimized --seeds 0,1,2,3,4
```

- `--optimized` takes the assembly order straight from `tree_opt.pkl`; drop it
  only if you want the sampler to draw an order from `tree.pkl`.
- The wrapper tries the seeds in order and keeps the first plan that passes the
  dense insertion replay. If **every** seed fails it restores the previous
  `motion.pkl` / `commands.pkl` / `validation.json` untouched — so always check
  the `success=true seed=<n>` line, or `stats.json` -> `motion_plan_attempts`.
- Budget ~5 min for `plumbers_block`, ~10-15 min for `cooling_manifold`; RRT
  wall-clock is not deterministic across CPUs.

Standalone validator, if you want the report outside the wrapper:

```bash
python - <<PY
from planning.validate_assembly_motion import validate
print(validate('assets/fabrica/$ASSEMBLY', '$LOG_DIR'))
PY
```

### Gotcha: always set `$ASSEMBLY`

`--assembly-dir assets/fabrica/` with an empty `$ASSEMBLY` loads no part poses
and fails fast (~0.5 s, identically for every seed) with
`KeyError: '<holder part id>'` — `KeyError: '2'` for `plumbers_block` (holder is
part 2), `KeyError: '1'` for `cooling_manifold`. It is not a planner bug; pass
the assembly name.

## 2. Regenerate `traj.npy` (and optionally an MP4)

Needs a desktop OpenGL session (`DISPLAY`). Planning and validation do not.

```bash
ROOT=kuka_pdz8_cm_aruco
RUN=$(basename "$LOG_DIR")          # plumbers_block_new_3 here; == "$ASSEMBLY" for a shipped dir

bash rendering/run_rendering_opengl.sh $ROOT "$ASSEMBLY" --run "$RUN"            # record MP4 + traj.npy
bash rendering/run_rendering_opengl.sh $ROOT "$ASSEMBLY" --run "$RUN" --paused   # interactive, variable speed, no MP4
bash rendering/run_rendering_opengl.sh $ROOT "$ASSEMBLY" --run "$RUN" --headless # xvfb (may fail on some GL drivers)
```

`--run` names the run-dir basename under `logs/$ROOT/`; drop it when the basename
already equals the assembly name. `--log-dir <path>` takes a fully explicit plan
dir instead, and `bash rendering/run_rendering_opengl.sh --help` lists the rest
(`--assembly-dir`, `--record-path`, `--frame-stride`, `--slowdown`). Calling the
renderer directly still works too:

```bash
python rendering/render_motion_plan.py \
  --assembly-dir assets/fabrica/$ASSEMBLY \
  --log-dir     "$LOG_DIR"
# optional: --record-path records/opengl/<root>/<name>.mp4   --frame-stride N   --pause-at-start
#           --slowdown N   (MP4 framerate / N; default 4 => 4x slower video)
```

The recorded MP4 is **4× slower than real time by default**. Pass `--slowdown 1`
for full speed (or any factor), or `export RENDER_SLOWDOWN=N` before the wrapper.
This only rescales the video framerate — frame content and `traj.npy` are
identical.

### Play it back slower / faster (interactive viewer)

Any run **without** `--record-path` / `--headless` opens the interactive OpenGL
viewer instead of writing an MP4. Add `--pause-at-start` (or `--paused` on the
wrapper) to open paused on the first frame:

```bash
# wrapper
bash rendering/run_rendering_opengl.sh $ROOT "$ASSEMBLY" --run "$RUN" --paused

# or the renderer directly
python rendering/render_motion_plan.py \
  --assembly-dir assets/fabrica/$ASSEMBLY \
  --log-dir     "$LOG_DIR" \
  --pause-at-start
```

In-viewer controls:

| Key / mouse | Action |
|---|---|
| `Space` | play / pause |
| `S` / `F` | slow down / speed up playback by 1.25× per press (prints `speed = N x` to stderr) |
| `V` | print `camera pos` + `camera look at` to stderr (feed back via `--camera-pos` / `--camera-lookat`) |
| left-drag | orbit · `Shift`+left-drag pan · wheel zoom |

`--pause-at-start` also makes the replay loop so you can re-watch at the chosen
speed; a plain (non-paused) interactive run plays through once and exits.
`--pause-at-start` cannot be combined with `--headless`. `--frame-stride N`
thins the replay to every Nth frame (affects the viewer, the MP4 and
`traj.npy` alike).

Every run of `render_motion_plan.py` (paused, headless or record) writes
`"$LOG_DIR"/traj.npy` — the per-frame pose of every part and the gripper across
the whole replayed plan (~40-120 MB, allow-pickle, gitignored). `--frame-stride
N` keeps only every Nth frame if size matters.

Only the dual-arm ROS bringup's `--visualize-held-parts` mode uses `traj.npy`;
the OpenGL viewer and real / mock FRI replay do not. `gazebo.launch.py ...
run_executor:=true` passes that flag unconditionally, so a plan dir with no
`traj.npy` fails to launch there — regenerate it, or run the executor by hand
without the flag.

## 3. Regenerate the Gazebo spawn snapshot (ROS repo)

Only if `fixture/` changed or you repointed `plan_selection.yaml`'s `log_dir`
(see the note under "What each step rebuilds"). From the ROS 2 workspace:

```bash
conda run -n fabrica-kuka-pdz8 python \
  lbr_dual_arm_pdz_bringup/tools/generate_gz_assets.py \
  --assembly "$ASSEMBLY" --fabrica-dir ~/Fabrica-pdz \
  --log-dir ~/Fabrica-pdz/"$LOG_DIR" \
  --out-dir lbr_dual_arm_pdz_bringup/config/plan_<name>
```

- Keep the same `--out-dir` the plan already uses (`config/plan_<name>/`, as
  named in `plan_selection.yaml`).
- With `colcon --symlink-install` no rebuild is needed.
- Kill any running `ign gazebo` first — `ros_gz_sim create -allow_renaming
  false` will not replace same-named entities in a live server.

## Safety boundary

Offline collision / kinematic / table-footprint results only. Not authorization
to execute on the physical cell — see `REPRODUCE_KUKA_PDZ8.md` "Safety boundary".
