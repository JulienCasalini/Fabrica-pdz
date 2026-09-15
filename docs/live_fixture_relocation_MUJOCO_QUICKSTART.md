# Quickstart: MuJoCo live fixture relocation

This is the offline simulation counterpart to [`live_fixture_relocation_QUICKSTART.md`](live_fixture_relocation_QUICKSTART.md). It generates a plausible board pose, immediately runs the real **phase-3 corrected-plan patcher**, then plays the newly corrected `motion.pkl` in MuJoCo.

It does **not** start ROS, camera lock-on, grippers, FRI, or hardware motion. The source plan is read-only.

## One-time setup

MuJoCo is pinned in [`environment-kuka-pdz8.yml`](../environment-kuka-pdz8.yml):

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda env update -f ~/Fabrica-pdz/environment-kuka-pdz8.yml
```

## Generate the pose, apply correction, and run headlessly

```bash
cd ~/Fabrica-pdz
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh
```

The shell runner activates `fabrica-kuka-pdz8`, samples a deterministic conservative world-frame offset (within ±1 cm XY and ±2° yaw), writes a simulated `fixture_pose_correction.json`, and calls `patch_motion_for_fixture_correction`. It creates a new output directory such as:

```text
/tmp/plumbers_block_new_3_mujoco_phase3_abcd1234/
├── fixture_pose_correction.json
├── motion.pkl
└── correction_report.json
```

`motion.pkl` is the new corrected phase-3 plan. Headless mode executes all selected MuJoCo frames and prints the frame count; it is suitable for CI or no-display machines.

## Run the latest real scan data in MuJoCo

Use the latest real fixture correction unchanged, with the reviewed-candidate file from the
same run, and start headlessly. This is the preferred comparison run because it avoids both a
new random pose and any GUI driver issue:

```bash
cd ~/Fabrica-pdz
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --correction logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/fixture_pose_correction.json \
  --approved-candidates logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/approved_pickup_candidates_20260914_212712.json \
  --out-dir /tmp/plumbers_block_new_3_latest_real_mujoco
```

The current latest correction is a single-arm hold measurement (`dx=-3.28 cm`, `dy=-15.01 cm`,
`yaw=+10.37°`). The tiny amount beyond 15 cm is preserved exactly: `--correction` accepts a
measured correction file without applying the random-pose input bound.

## Run visually in MuJoCo

```bash
cd ~/Fabrica-pdz
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh --viewer --realtime
```

The default viewer is the established dual-KUKA/PDZ MuJoCo scene from the ROS workspace: it uses the robot visual meshes, all five colored part meshes, collision geometry, and the existing grasp-weld replay logic. The fixture is intentionally omitted because its complex collision geometry destabilizes replay; the production patcher has already performed the fixture-aware correction checks. The runner applies the board correction to the pickup parts before playback.

Close the viewer window to stop it. Nothing leaves MuJoCo.

## Supply an exact generated pose

All values are in `world`, matching the correction JSON and production patcher:

```bash
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --dx-m 0.008 --dy-m -0.006 --yaw-deg 1.5 --viewer
```

The input bound is ±15 cm for each XY component and ±20° yaw:

```bash
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --dx-m 0.15 --dy-m -0.15 --yaw-deg 20
```

The bounds do not guarantee reachability: if phase 3 finds a corrected-pickup IK or collision-path failure, it stops without producing a plan. `plumbers_block_new_3` has a smaller practical pickup workspace, so start with a small pose.

## Reuse reviewed IK candidates (optional)

By default the simulator has no human-approved candidate file, so the patcher logs `no approved candidate` and performs its deterministic legacy 16-seed least-motion IK search. That is a valid correction path, but it is not equivalent to the reviewed-candidate branch used by a hardware run.

To exercise the reviewed branch, the candidate JSON must be created for the **same exact correction** and source `motion.pkl`. Do not pass candidates from a real scan to a different simulated board pose: the patcher recomputes FK against the simulated correction and fails closed if they are stale.

First run a known explicit pose and retain its correction:

```bash
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --dx-m 0.008 --dy-m -0.006 --yaw-deg 1.5 \
  --out-dir /tmp/mujoco_candidate_source
```

Run the normal plan-only reviewer for that exact correction, then rerun the simulator with the same pose and selection file:

```bash
python -m planning.tools.review_fixture_pickup_ik \
  --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --assembly-dir assets/fabrica/plumbers_block \
  --correction /tmp/mujoco_candidate_source/fixture_pose_correction.json \
  --out /tmp/mujoco_approved_candidates.json

scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --dx-m 0.008 --dy-m -0.006 --yaw-deg 1.5 \
  --approved-candidates /tmp/mujoco_approved_candidates.json \
  --out-dir /tmp/mujoco_reviewed_plan --viewer
```

The patch log should then say `reused approved candidate directly`, not `no approved candidate`.

## Generate repeatable random poses

```bash
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --rng-seed 42 --max-xy-m 0.01 --max-yaw-deg 2
```

For random sampling from the full permitted envelope:

```bash
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --rng-seed 42 --max-xy-m 0.15 --max-yaw-deg 20
```

## Persist and validate a run

`--out-dir` must name a directory that does not exist, preventing overwrite:

```bash
scripts/live_fixture_relocation/04_mujoco_corrected_plan.sh \
  --out-dir /tmp/plumbers_block_new_3_mujoco_review --viewer
```

Revalidate the correction separately:

```bash
cd ~/Fabrica-pdz
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
python -m planning.tools.validate_corrected_fixture_plan \
  --source-log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --corrected-dir /tmp/plumbers_block_new_3_mujoco_review
```

| Option | Effect |
|---|---|
| `--viewer` | Open the MuJoCo viewer; omit for headless execution. |
| `--realtime` | Pace visual playback at MuJoCo's timestep. |
| `--stride N` | Display every Nth waypoint only; never changes the corrected plan. |
| `--serial` | Disable phase-3 worker processes for debugging. |
| `--approved-candidates PATH` | Reuse plan-only reviewed goals for the identical simulated correction. |
| `--correction PATH` | Replay an existing real or simulated correction JSON exactly. |
| `--log-dir PATH` | Select another offline plan. |
| `--assembly-dir PATH` | Select the matching assembly assets. |
| `--backend placeholder` | Use the former capsule-only diagnostic viewer; normally leave the default `full`. |

## Trajectory-conditioning status

The production correction patcher now makes a dense direct joint-space reconnect by default
after a held part has cleared the corrected fixture. Every point is exact-self-collision checked;
if that chord is invalid, it falls back to the established Cartesian/RRT-STOMP reconnect. This
avoids an IK-branch handoff where a corrected fixture-exit pose was joined directly to a reused
nominal-tail posture. `correction_report.json` records the selected
`fixture_exit_reconnect` mode, and `validate_corrected_fixture_plan` requires it for a reused
nominal tail. The same patcher is used by this MuJoCo command and the real FRI execution wrapper.

### Vertical-retract conditioning: resolved

The corrected local retreat now follows the nominal planner's strategy. It solves the exact
vertical Cartesian retreat upward from the corrected grasp at 5 mm IK knots, seeded and
regularized from the preceding knot, then joint-interpolates those accepted knots to the 1 mm
execution cadence. The reverse of that lift is used for descent, so the grasp and hover joints
are exactly continuous across approach, close, and lift.

Each 5 mm knot is a hard gate: no joint may change by more than 2 deg and the scaled-Jacobian
inverse condition (`sigma_min / sigma_max`) must be at least 0.02. A failed gate rejects the
local retreat and requires a different reviewed pickup branch or retreat plan; it never passes a
large step to the executor.

For the recorded `plumbers_block_new_3` correction (`dx=-3.28 cm`, `dy=-15.01 cm`,
`yaw=+10.37 deg`), this removes the prior part-4 first-lift A5 change of 0.0706 rad (4.04 deg).
The verified patched plan's first 1 mm A5 increment is `-0.000126 rad` (`-0.0072 deg`), and its
largest local-lift execution step is `0.001455 rad` (`0.0834 deg`). The production patcher is
shared by this MuJoCo flow and the real FRI wrapper; the real-hardware gate still requires its
normal validated report/hash checks.
