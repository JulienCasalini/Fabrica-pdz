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
