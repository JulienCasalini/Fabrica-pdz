# Reproducing the KUKA + full PDZ 8 mm assembly plans

This handoff reproduces the complete offline geometric/kinematic plans for the
Plumber's block and cooling manifold.  It uses two KUKA iiwa7 arms, the complete
PDZ gripper collision geometry (base/chassis, connector structure, D405 box,
fingers), and 8 mm pads.

The shipped reference artifacts are already densely validated.  Regeneration
reruns target-gripper collision/IK checks, sequence selection, fixture
generation, RRT motion planning, and an independent dense insertion replay.

## Tested platform

- Ubuntu 22.04 x86-64
- Python 3.10.0 in Conda
- CMake 3.22 and GCC 11
- A desktop OpenGL session for interactive rendering
- CPU-only planning; no NVIDIA GPU or Isaac Lab installation is required

Linux is strongly recommended.  The RedMax/OpenGL build has Windows and macOS
branches, but this KUKA handoff has not been validated on either platform.

## 1. Clone the exact branch and its C++ dependencies

The supervisor needs access to the `JulienCasalini/Fabrica-pdz` repository.
Using HTTPS avoids requiring a configured GitHub SSH key:

```bash
git clone --recurse-submodules --branch dual-arm-kuka \
  https://github.com/JulienCasalini/Fabrica-pdz.git
cd Fabrica-pdz
```
Then chekout to the kuka branch of the project to update your files 

```bash
git checkout -B dual-arm-kuka origin/dual-arm-kuka
```

If the repository was cloned without submodules:

```bash
git submodule update --init --recursive
```

## 2. Install Ubuntu build/runtime packages

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake pkg-config ffmpeg graphviz xvfb \
  libgl1-mesa-dev libglu1-mesa-dev \
  libx11-dev libxi-dev libxrandr-dev libxinerama-dev \
  libxcursor-dev libxxf86vm-dev
```

`xvfb` is only for attempted headless recording.  Interactive rendering needs
an actual graphical session and working OpenGL driver.

## 3. Create the known-working Python environment

Install Miniconda or Mambaforge, then from the repository root:

```bash
conda env create -f environment-kuka-pdz8.yml
conda activate fabrica-kuka-pdz8
python -m pip install ./simulation
```

Do not use `pip install --user` in this environment.  Pickle compatibility and
geometry behavior are sensitive to Python, NetworkX, Trimesh, Manifold3D, and
FCL versions; the dedicated environment file pins the versions used for the
successful result.

Run the fast preflight:

```bash
python planning/check_kuka_pdz8_reproduction.py
```

Run a fresh dense collision replay of both shipped plans:

```bash
python planning/check_kuka_pdz8_reproduction.py --deep
```

Expected result: both assemblies report `fresh dense validation passes`.  The
saved reports contain 4 insertion segments / 952 samples for Plumber's block
and 6 / 796 for the cooling manifold, with no invalid collisions.  The cooling
plan has 51 intentional terminal ground-support samples.

## 4. Inspect the shipped plans

The included plans are under `logs/kuka_pdz8_table111x115`.  To open the viewer
paused on its first frame, run one assembly at a time:

```bash
bash rendering/run_rendering_opengl.sh \
  kuka_pdz8_table111x115 plumbers_block --paused
```

Then close that window and run:

```bash
bash rendering/run_rendering_opengl.sh \
  kuka_pdz8_table111x115 cooling_manifold --paused
```

Controls: Space plays/pauses, left-drag orbits, Shift+left-drag pans, the mouse
wheel zooms, `S`/`F` changes speed, and `V` prints the camera coordinates.
Reviewed MP4 files are included under
`records/opengl/kuka_pdz8_table111x115`.

## 5. Regenerate both plans

Choose a new experiment name; the driver refuses to overwrite a non-empty run.
On a workstation with at least 32 logical CPU cores:

```bash
NUM_PROC=30 MOTION_SEEDS=0,1,2,3,4 \
  bash planning/run_kuka_pdz8_targets.sh supervisor_reproduction
```

On a smaller machine, reduce parallelism, for example:

```bash
NUM_PROC=8 MOTION_SEEDS=0,1,2,3,4 \
  bash planning/run_kuka_pdz8_targets.sh supervisor_reproduction
```

The default mode reuses only the reviewed precedence/contact graphs.  It then
recomputes all gripper-specific and trajectory-specific stages.  This is the
recommended cross-machine reproduction because RedMax precedence simulation is
the most platform-sensitive step.

For a complete recomputation starting from the assembly meshes:

```bash
REGENERATE_PRECEDENCE=1 PRECEDENCE_NUM_PROC=8 NUM_PROC=8 \
MOTION_SEEDS=0,1,2,3,4 \
  bash planning/run_kuka_pdz8_targets.sh supervisor_from_meshes
```

After either run:

```bash
python planning/check_kuka_pdz8_reproduction.py \
  --log-root logs/supervisor_reproduction --deep
```

The reference run took about 5 minutes for Plumber's block and 10 minutes for
the cooling manifold for the accepted motion-planning attempts.  Retargeting,
fixture generation, failed RRT seeds, compilation, and lower core counts add to
the wall-clock time.  Budget roughly 30-60 minutes for both on a typical
workstation, but RRT runtime is not deterministic across CPUs.

## 6. ArUco pickup fixture (`--markers aruco`)

Either pickup fixture can be regenerated with a flush multi-material ArUco board,
plain 8 mm mounting holes on a 5 cm grid, and a wider/deeper gripper pass-through
channel.  This is opt-in: `planning/run_fixture_gen.py` defaults to
`--markers none`, so `run_kuka_pdz8_targets.sh` and the shipped
`logs/kuka_pdz8_table111x115` plans are byte-for-byte unchanged.  The ArUco path
never touches the reviewed sequence / grasps / precedence graph — it only
reshapes the tooling.

- **Five-command tutorial for any assembly:** `docs/aruco_pickup_fixture_quickstart.md`
- **Deep dive** (schema, print flow, every tunable, fixture-pose recipe):
  `docs/aruco_pickup_fixture.md`

`--marker-max-footprint W H` is the hard cap for the widened board (cm).
`25 20` (default) is the Plumber's block value and keeps that fixture
byte-identical; `30 30` (the full modelled KUKA envelope) is needed for the
cooling manifold.  If the leftover bare perimeter is tight the generator now
shrinks the marker to fit (down to a 12 mm floor, `status: markers_small`)
instead of failing.

### 6a. Plumber's block

Regenerate only the fixture and the motion plan (the assembly sequence and grasps
are reused from the shipped reference; fixture geometry never changes them):

```bash
REF=logs/kuka_pdz8_table111x115/plumbers_block
OUT=logs/kuka_pdz8_pb_aruco/plumbers_block

python planning/prepare_kuka_pdz8_reproduction.py --reference-dir "$REF" --output-dir "$OUT"
cp "$REF"/grasps.pkl "$REF"/tree_opt.pkl "$OUT"/

python planning/run_fixture_gen.py \
  --assembly-dir assets/fabrica/plumbers_block --log-dir "$OUT" \
  --optimized --markers aruco

python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/plumbers_block --log-dir "$OUT" \
  --optimized --seeds 0,1,2,3,4

python - <<'PY'
from planning.validate_assembly_motion import validate
print(validate('assets/fabrica/plumbers_block', 'logs/kuka_pdz8_pb_aruco/plumbers_block'))
PY
```

What `--markers aruco` produces, all under `"$OUT"/fixture/`:

- `fixture.obj` - watertight single-material reference solid, footprint **25 x 20 x
  4.5 cm** (the raw carved board is ~20 x 20; the `-X`/`+X` slab rim is widened to
  25 cm, slab layer only, so the mould pockets, the Z height and `pickup.json` are
  untouched).  `pickup.json` is bit-for-bit the shipped layout.
- `markers.json` - the perception input / robot-side lookup.  6 ArUco markers,
  `DICT_4X4_50`, ids `0-5` (three on each `-X`/`+X` edge), coplanar on the slab
  top.  Per marker: `size_cm/size_m`, `center_cm`, `corners_cm` (OpenCV
  TL,TR,BR,BL order, same cm frame as `fixture.obj` vertices), `obj_points_m`
  (those corners in metres) and `T_fixture_marker_m` (4x4 pose of the marker in
  the fixture frame, metres, identity rotation, `+Z` up).  A top-level `opencv`
  block gives `marker_length_m` + `board_obj_points_m` ready to feed straight
  into `cv2.aruco.Board` / `estimatePoseBoard` -> `T_camera_fixture` in metres.
  **Marker side is ~23.55 mm (rim-limited, not the 30 mm nominal);** the robot
  must read `opencv.marker_length_m` from this file, never hardcode it, and
  re-read after any regeneration.  `status: ok`.  Full schema + the
  fixture-pose recipe: `docs/aruco_pickup_fixture.md`.
- `fixture_body.stl` + `fixture_markers_white.stl` + `fixture_markers_black.stl`
  (millimetres, `x10`) and `fixture.3mf` - the 3-material print set: base
  skeleton (any colour) + light border/code + black fill, recessed 2.5 mm.
  `vol(body) + vol(white) + vol(black) == vol(fixture.obj) x 1000`.  The body STL
  carries a few open edges on the recess rims (PrusaSlicer auto-repairs on
  import); `fixture.obj` itself is watertight.  The "white" inlay may be printed
  a light saturated matte yellow instead of white (ArUco thresholds on
  luminance) - see `docs/aruco_pickup_fixture.md` §4.
- **8 mm mounting holes**: plain through-bores on the 5 cm lattice, **rim ring
  only** - the four clamp corners are always drilled, plus any other outer-ring
  point that clears the pockets and the ArUco white-footprints.  No interior
  holes, no countersink.  The envelope is unchanged by the holes.

Downstream perception builds a `cv2.aruco.Board` from `markers.json`
(`opencv.board_obj_points_m` + `opencv.marker_length_m`) and recovers the fixture
pose; apply the native->graspplanning / native->gazebo transforms from
`kuka_plumbers_block_fixture_pose_handoff.md` as needed.  Regenerating the fixture
makes any existing `motion.pkl` / `traj.npy` in that log dir stale — the
`run_motion_plan_reliable.py` step above rebuilds `motion.pkl`; regenerate
`traj.npy` with `rendering/render_motion_plan.py` (see
`docs/aruco_pickup_fixture_quickstart.md` §6a).  It **also** makes the ROS-side
Gazebo asset snapshot stale — see §7.

Last regeneration: motion planning accepted on seed 0 (first attempt); fresh
dense validation `success: True`, `failures: []`, 4 insertion segments / 952
samples - identical to the shipped reference; marker side 23.55 mm, `status: ok`.

### 6b. Cooling manifold

Same flow, with the full KUKA footprint cap.  The 7-part board plus the deep
gripper reliefs fill the fixture, so the `-X`/`+X` slab rim is widened to the
30 x 30 cm envelope to expose a bare marker strip:

```bash
REF=logs/kuka_pdz8_table111x115/cooling_manifold
OUT=logs/kuka_pdz8_cm_aruco/cooling_manifold

python planning/prepare_kuka_pdz8_reproduction.py --reference-dir "$REF" --output-dir "$OUT"
cp "$REF"/grasps.pkl "$REF"/tree_opt.pkl "$OUT"/

python planning/run_fixture_gen.py \
  --assembly-dir assets/fabrica/cooling_manifold --log-dir "$OUT" \
  --optimized --markers aruco --marker-max-footprint 30 30

python planning/run_motion_plan_reliable.py \
  --assembly-dir assets/fabrica/cooling_manifold --log-dir "$OUT" \
  --optimized --seeds 0,1,2,3,4

python - <<'PY'
from planning.validate_assembly_motion import validate
print(validate('assets/fabrica/cooling_manifold', 'logs/kuka_pdz8_cm_aruco/cooling_manifold'))
PY
```

Outputs, all under `"$OUT"/fixture/`:

- `fixture.obj` - watertight single-material solid, footprint **30 x 25 x 4.5 cm**
  (raw carved board ~20 cm in X; the `-X`/`+X` slab rim widened to 30 cm, slab
  layer only).  `pickup.json` matches the shipped cooling manifold layout to
  1e-14.
- `markers.json` - `DICT_4X4_50`, ids `0-5`, **6 markers at 30.00 mm**
  (`status: ok`); three on each `-X`/`+X` edge (`x = -/+ 12.9 cm`), coplanar at
  `z = 0.5 cm`.  Same schema and `opencv` block as Plumber's block.  **Marker
  side here is 30.00 mm, vs 23.55 mm for Plumber's block - always read
  `opencv.marker_length_m` from the file, never hardcode it.**
- `fixture_body.stl` + `fixture_markers_white.stl` + `fixture_markers_black.stl`
  (mm, `x10`) + `fixture.3mf` - the 3-material print set;
  `vol(body) + vol(white) + vol(black) == vol(fixture.obj) x 1000` (exact to
  < 0.05 mm3).
- **8 mm mounting holes**: plain through-bores on the 5 cm lattice, rim ring only
  (4 clamp corners + any other outer-ring point clear of pockets and ArUco
  white-footprints; interior points not attempted).

Last regeneration: fixture generated in ~1.6 s; ArUco markers 30.00 mm,
`status: ok`; `pickup.json` identical to the shipped reference to 1e-14; body +
markers volume split exact.  Motion planning: seed 0 failed the move-arm
transport path, **seed 1 accepted** (2nd attempt, ~460 s); fresh dense
validation `success: True`, `failures: []`, **6 insertion segments / 796
samples**, 51 intended terminal ground-contact samples - identical to the
shipped reference.  The only footprint change is the fixture itself
(`[-15, 15] x [-62.7, -37.7]` cm vs `[-12.5, 12.5]`), still `within_table`.
Full detail in `"$OUT"/stats.json` (`motion_plan_attempts`) and
`"$OUT"/validation.json`.

## 7. Plan file locations

The pipeline produces four assembly plans across two log roots. The executor
(`real_robot/run.py --fn <motion.pkl>`), the viewer
(`rendering/run_rendering_opengl.sh <log-root> <assembly>`, or
`run_rendering_blender.sh`; add `--run <basename>` / `--log-dir <path>` when the
run dir is not named after the assembly) and the validator all take one of these
directories:

| Plan | Directory | In git? |
|---|---|---|
| Plumber's block, shipped countersunk fixture | `logs/kuka_pdz8_table111x115/plumbers_block/` | yes (commit `bc5505b`) |
| Cooling manifold, shipped countersunk fixture | `logs/kuka_pdz8_table111x115/cooling_manifold/` | yes |
| Plumber's block, ArUco fixture | `logs/kuka_pdz8_pb_aruco/plumbers_block/` | no - local only, §6a |
| Cooling manifold, ArUco fixture | `logs/kuka_pdz8_cm_aruco/cooling_manifold/` | no - local only, §6b |

Each directory holds the same artifact set. The executor plays **`motion.pkl`**
(the joint trajectory), with `grasps.pkl` (arm / gripper / ft-sensor metadata),
`commands.pkl` and `fixture/` read from alongside it.

How each is generated:

- `logs/kuka_pdz8_table111x115/*` are committed; rebuild with
  `bash planning/run_kuka_pdz8_targets.sh <exp_name>` (§5).
- `logs/kuka_pdz8_pb_aruco/*` and `logs/kuka_pdz8_cm_aruco/*` are gitignored and
  produced by the §6a / §6b command blocks.
- `motion.pkl` and `commands.pkl` are written by `planning/run_motion_plan.py`
  (~lines 466-469), driven by `planning/run_motion_plan_reliable.py`, which tries
  seeds 0-4 and keeps the first that passes the dense insertion replay.
- Transport trajectory repair is **on by default** since 2026-09-04
  (`config.TRANSPORT_REPAIR_ENABLED = True`). The `run_motion_plan[_reliable].py`
  commands above therefore produce repaired transport paths; pass
  `--repair-transport off` to reproduce the pre-repair planner. See
  `docs/transport_repair_flag_reference.md` and
  `docs/transport_repair_default_on_handoff.md`.
- To rebuild only the trajectory-side artifacts of an existing plan dir (motion
  plan, `traj.npy` render, Gazebo spawn snapshot) without redoing sequence /
  grasps / fixture, see `docs/regen_motion_render_gazebo_quickstart.md`.

### Downstream consumer: the dual-arm ROS / Gazebo bringup

The `lbr_dual_arm_pdz_bringup` package (ROS 2 workspace, separate repo) also
replays these plans, selected in its `config/plan_selection.yaml` by a `log_dir`
pointing at one of the dirs above. For Gazebo it does **not** read that dir's
`fixture/` live — it spawns from a **pre-baked snapshot** it keeps under
`config/plan_<name>/` (`spawn_poses.json` + `models/**`), generated once by that
package's `tools/generate_gz_assets.py` from `<log-dir>/fixture/{fixture.obj,
pickup.json}` + `assets/fabrica/<assembly>/{0..N}.obj`.

**So any fixture re-gen or re-plan here, and any repoint of that `log_dir`, makes
the snapshot stale** — Gazebo then shows the old fixture shape and old pickup
poses against the new `motion.pkl`. Re-run `generate_gz_assets.py` with the same
`--out-dir` on the ROS side (no `colcon build` needed with `--symlink-install`;
kill any running `ign gazebo` first). `traj.npy` (held-part viz, §6a) is the
other ROS-side artifact that must be regenerated.

## Fixed geometry and success-critical parameters

- Table surface: 111 cm wide x 115 cm deep.
- Planner table bounds: X `[-55.5, 55.5]` cm, Y `[-87.7, 27.3]` cm.
- KUKA base centers: 84 cm apart; 27 x 23 x 2.5 cm steel blocks.
- Final assembly center: `[0, -15, 0]` cm.
- Full PDZ 8 mm-pad model: `gripper=pdz`.
- Closed pad gap: 12 mm; per-finger stroke: 32 mm.
- Cooling parts 0 and 4 use a 13 mm feature, leaving only 1 mm total modeled
  width margin.  Actual pad thickness, compression, parallelism, and the closed
  stop are therefore the tightest physical parameters.
- The fixture starts at Y `-62.7` cm.  Do not substitute the old positive-Y
  fixture or model it as the legacy 1 m-tall blocking wall.
- Keep RRT edge checking at 0.01 rad or finer and retain the validated raw-path
  fallback when smoothing produces a collision.
- The preferred cooling sequence in
  `planning/configs/kuka_pdz8_cooling_manifold_sequence.json` is intentional;
  changing its holder grasp for part 6 can create an exact dual-arm collision.

More engineering rationale and the selected grasp IDs are recorded in
`PATH_PLANNING_NOTES.md`.

## Likely cross-machine issues

1. **Missing submodules:** CMake errors mentioning `libigl` or `pybind11`
   usually mean the clone omitted `--recurse-submodules`.
2. **RedMax build failure:** verify the Ubuntu OpenGL/X11 development packages
   above are installed, activate the Conda environment, then rerun
   `python -m pip install --force-reinstall --no-deps ./simulation`.
3. **Wrong packages imported:** avoid ROS/user-site contamination by running
   `PYTHONNOUSERSITE=1 python planning/check_kuka_pdz8_reproduction.py`.  If
   this changes the result, recreate the dedicated environment and do not
   source ROS before planning.
4. **Headless GLFW/OpenGL failure:** `xvfb-run` can still fail on some drivers.
   Planning and dense validation do not require a viewer.  Render from a native
   desktop session, or use the included MP4s.
5. **RRT variation:** seeds are fixed, but floating-point/FCL differences and
   CPU scheduling can alter timing and paths.  The reliable wrapper tries five
   seeds and accepts only a freshly validated plan; it preserves an existing
   valid plan if all attempts fail.
6. **Pickle incompatibility:** use Python 3.10 and the pinned environment.  Do
   not load the artifacts in an untrusted context; pickle is executable data.
7. **Disk usage:** the compact checked-in plans are about 9 MB.  Rendering
   creates `traj.npy` caches totaling roughly 116 MB, and repeated planning runs
   can grow `logs/`; these generated files are ignored by Git.
8. **Git access or large-file policy:** the largest checked-in mesh is about
   7.2 MB, so Git LFS is not required.  A private repository still requires the
   supervisor to be granted access.

## Safety boundary

These are offline collision, kinematic, and table-footprint results.  They are
not authorization to execute on the physical cell.  Real deployment still
requires frame/calibration verification, payload and controller validation,
cable-clearance checks, tolerance margins, speed limits, guarded approaches,
stop conditions, and supervised low-speed commissioning.
