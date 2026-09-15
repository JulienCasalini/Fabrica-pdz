# MuJoCo quickstart: live fixture relocation phase 3

This runs the real corrected-plan patcher locally, with a simulated fixture pose, then plays the resulting new `motion.pkl` in MuJoCo. It skips the live camera/lock-on phases entirely and does not start ROS or command hardware.

The default pose is a seeded random displacement within ±1 cm XY and ±2° yaw: deliberately conservative because the checked-in fixture can have pickup-IK reachability limits well inside the patcher's broad bound. The runner supports the requested maximum envelope of ±15 cm in each world XY component and ±20° yaw; a sample at its edge can correctly be rejected by the production IK/collision patcher.

```bash
cd ~/Fabrica-pdz
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
python -m planning.tools.run_mujoco_fixture_relocation
```

That immediately does phase 3: creates a fresh `/tmp/plumbers_block_new_3_mujoco_phase3_*` directory, writes `fixture_pose_correction.json`, calls `patch_motion_for_fixture_correction`, and runs the corrected stream headlessly through MuJoCo. The printed directory contains the corrected `motion.pkl` and `correction_report.json`.

For an interactive view:

```bash
python -m planning.tools.run_mujoco_fixture_relocation --viewer --realtime
```

Use a reproducible explicit board pose (world frame):

```bash
python -m planning.tools.run_mujoco_fixture_relocation \
  --dx-m 0.008 --dy-m -0.006 --yaw-deg 1.5 --viewer
```

To sample anywhere in the full permitted simulation envelope:

```bash
python -m planning.tools.run_mujoco_fixture_relocation \
  --max-xy-m 0.15 --max-yaw-deg 20 --rng-seed 42
```

`--out-dir /tmp/my_phase3` must name a directory that does not already exist. `--serial` disables the patcher's worker processes for easier debugging. `--stride N` controls visual playback decimation only; it never changes the generated plan.
