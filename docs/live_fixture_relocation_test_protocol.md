# Test protocol — first live run of live fixture relocation (`plumbers_block_new`)

**Audience: an agent running this together with the user, live, on the real KUKA/PDZ rig.**
Not a solo checklist — read every "STOP" as a hard gate: get the user's explicit go-ahead in
their own words before the next command, don't infer consent from silence or from an earlier
"yes" to a different step. This feature has never run against real hardware before; assume
nothing about the wiring, the fixture's actual displacement, or the gripper state is verified
until this protocol verifies it.

Background: [`live_fixture_relocation_handoff.md`](live_fixture_relocation_handoff.md) (what
lives where), [`live_fixture_relocation_quickstart.md`](live_fixture_relocation_quickstart.md)
(the bare commands, no gating).

## Ground rules for the agent

1. **Never run anything that can command robot motion without the user first confirming, in
   this session, that they are physically present, watching the arm, and have a hand near the
   e-stop.** This applies every time motion is about to start, not just once at the top.
2. **Never skip a phase or merge two STOPs into one confirmation.** If the user says "just do
   the whole thing," push back and still go phase by phase — this is the first real run.
3. If any command errors, hangs past its expected time, or produces a number that looks wrong
   (huge correction, arm moving toward something it shouldn't), **stop and report it plainly**
   rather than retrying or working around it silently.
4. Read outputs back to the user in plain terms at each STOP (not just "done") — e.g. state the
   actual `dx_m`/`dy_m`/`dyaw_rad` numbers, not just "correction computed."
5. Use a fresh `SCRATCH_DIR` (e.g. timestamped) every run of Phase 6 — never reuse one.

---

## Known-good INIT pose (captured 2026-09-06 first live run)

Full dual-arm joint configuration saved to
[`live_fixture_relocation_init_pose.json`](live_fixture_relocation_init_pose.json).
On every future live test, **move both arms to this configuration first**, before Phase 3 —
`hold` = `lbr_one` (left / `realsense_1`), `move` = `lbr_two` (right / `realsense_2`).
From this pose the `hold` wrist camera already looks roughly at the `plumbers_block_new_3`
fixture, so Phase 3's "jog an arm into view" step is usually unnecessary.

- `lbr_one` (left/hold) A1..A7 rad: `[0.7756, 0.6989, -0.2197, -1.3707, 0.0706, 1.0990, 1.9693]`
- `lbr_two` (right/move) A1..A7 rad: `[-0.4852, 0.5841, 0.0208, -1.7537, 0.0134, 0.8056, -0.4751]`
- grippers: all four finger joints at 0.0

---

## Phase 0 — pre-flight (agent does this alone, read-only, before involving the user)

No robot/camera interaction. Confirm the software side is ready so Phase 1's STOP is about the
robot, not a missing file.

```bash
# 1. nominal pose export exists and is fresh (Fabrica-pdz)
ls -la ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/nominal_world_pose.json
# if missing/stale: cd ~/Fabrica-pdz && conda activate fabrica-kuka-pdz8 &&
#   python -m planning.tools.export_fixture_nominal_pose --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3

# 2. vision container is up
docker ps --filter name=vision

# 3. fixture-relocation-scan is copied into the container and importable there
docker cp ~/fixture-relocation-scan vision:/workspace/fixture-relocation-scan
docker exec vision bash -lc "source /opt/ros/humble/setup.bash && source /opt/thesis-venv/bin/activate && cd /workspace/fixture-relocation-scan && python3 -c 'import fixture_relocation_scan.scan_fixture'"

# 4. lbr_dual_arm_pdz_bringup is built and tools/run_corrected_plan.sh is present + executable
ls -la ~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 pkg executables lbr_dual_arm_pdz_bringup | grep plan_executor
```

Report the results to the user in one short summary before moving to Phase 1.

---

## Phase 1 — STOP: robot ready?

Ask the user directly:
- Is the real dual-arm KUKA rig powered, FRI connected, and in a state where `hardware.launch.py`
  can bring it up?
- Are they physically at the rig (or someone is) with a hand near the e-stop for the rest of
  this session?
- Which control mode do they want for this first test — **position control** (simplest, matches
  `QUICKSTART.md`'s "Real FRI, position" row) unless they ask for impedance?

**Do not proceed past this point without an explicit yes to all three.**

### Live-run note (2026-09-06 first run) — control mode

On this rig, "impedance" means the **KUKA OS proprietary FRI joint-impedance controller running
in the KUKA controller cabinet**. Our ROS 2 side does **not** run an impedance controller — we
only stream **position commands** over FRI; the cabinet's impedance law tracks them underneath.
So for the purposes of this protocol the ROS 2 bringup / executor is still the **position**
path (`hardware.launch.py` position command interface, `hardware_plan_executor_node`); the
impedance behaviour is entirely on the KUKA side and is selected on the KUKA pendant/OS, not by
a ROS launch argument.

Once confirmed, ask the user to bring up the robot themselves (they know their own bringup
routine/terminal layout best) — e.g.:
```bash
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_bringup hardware.launch.py
```
Wait for them to confirm it's up, then verify from the agent side, read-only:
```bash
timeout 5 ros2 topic hz /left/ee_pose
timeout 5 ros2 topic hz /right/ee_pose
```
Both should report a rate. If not, stop and ask the user to check the bringup terminal's output
before continuing.

---

## Phase 2 — STOP: camera pipeline

Ask the user to start whatever they normally use to bring up the RealSense driver + rectification
for both wrist cameras (this session found the topics registered but **not publishing** when
checked cold — the driver pipeline is a separate process the user starts, not something this
protocol should guess the exact command for). Once they say it's up, verify read-only:
```bash
timeout 5 ros2 topic hz /realsense_1/camera/color/image_rect
timeout 5 ros2 topic hz /realsense_1/camera/color/camera_info
timeout 5 ros2 topic hz /realsense_2/camera/color/image_rect
timeout 5 ros2 topic hz /realsense_2/camera/color/camera_info
```
All four must report a rate before moving on. If only one side is up, ask whether to proceed
single-arm or wait for both (needed for the `--both` combine step).

---

## Phases 3–5 — the scan itself: use the viewpoint-planner protocol

The ad-hoc half-circle **orbit scan path has been removed** from `scan_fixture.py`. The scan
now always runs the tested `fixture_scan` viewpoint planner
(`fixture_scan/pipeline.py::run_full_plan` — geometry funnel → IK/state-validity pre-filter
→ diverse select → 2-opt order → tiered trajectory generation, with `table` + `mock_box` +
the estimated fixture box published into the namespaced MoveIt scene).

**Run [`fixture_scanning_viewpoint_planner_test_protocol.md`](fixture_scanning_viewpoint_planner_test_protocol.md)
Phases 3–8** for the scan. In short, per arm, in the `vision` container:

```bash
python3 -m fixture_relocation_scan.scan_fixture --arm hold --plan-viewpoints \
  --nominal-pose $FIXDIR/nominal_world_pose.json \
  --motion-pkl   ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/motion.pkl \
  --out-dir $FIXDIR --capture-depth --dwell-s 0.75
```

which parks the idle arm, plans in-process from the measured scanning-arm state, drives the
planned viewpoints, locks on, averages, and writes `hold_board_pose.json`; then `--arm move`;
then `--both` to combine into `fixture_pose_correction.json`. `--report-only` (no motion,
lock-on sanity check) and `--capture-only-current` still work unchanged. The frame-chain
sanity check, the per-arm scan gates, and the `dx_m` / `dy_m` / `dyaw_rad` plausibility STOP
are all in that protocol. Once `fixture_pose_correction.json` exists, come back here at
Phase 6.

---

## Phase 6 — STOP: patch the plan (no motion yet, but decide the execution mode)

Ask the user to pick a fresh scratch dir and confirm which mode to run next:
```bash
SCRATCH_DIR=/tmp/plumbers_block_new_3_corrected_$(date +%Y%m%d_%H%M%S)
```
Ask: **Gazebo/mock first (recommended for a first test) or straight to real FRI?** If real FRI,
also confirm: position control (as set up in Phase 1) or a different mode, and whether the
servo grippers should be armed for this run (needs a third terminal — see
`lbr_dual_arm_pdz_bringup/QUICKSTART.md`'s Grippers section — only needed if this run should
actually grasp, not just approach).

Run the patch (safe — writes only to `$SCRATCH_DIR`, never touches the log dir):
```bash
cd ~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash

conda run -n fabrica-kuka-pdz8 --no-capture-output --cwd ~/Fabrica-pdz python -m planning.patch_motion_for_fixture_correction \
  --log-dir ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --assembly-dir ~/Fabrica-pdz/assets/fabrica/plumbers_block \
  --correction ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/fixture_pose_correction.json \
  --out-dir "$SCRATCH_DIR"
```
If this raises (IK/path failure, or the 15cm/30° bound), **stop and report the exact error** —
do not retry with `--seed`/`--optimized` overrides without the user's input on why the default
might be wrong.

If it succeeds, **STOP and confirm with the user before running the executor** — this is a
second, separate go/no-go from the correction-number review (viewpoint-planner protocol
Phase 8), even if they already said the numbers looked fine.

---

## Phase 7 — STOP: run the corrected plan

**Gazebo/mock path** (if chosen in Phase 6) — bring up Gazebo first in one terminal, ask the
user to confirm it's spawned, then:
```bash
ros2 launch lbr_dual_arm_pdz_bringup gazebo.launch.py plan:=plumbers_block_new
# separate terminal:
ros2 run lbr_dual_arm_pdz_bringup plan_executor_node "$SCRATCH_DIR" \
  --robot-name lbr_dual_arm_pdz --gripper-backend sim --visualize-held-parts --use-sim-time --on-failure continue
```

**Real FRI path** (only after Gazebo has been tried successfully, unless the user explicitly
wants to skip straight to hardware): confirm hardware.launch.py (Phase 1) is still up, confirm
grippers if needed (see Phase 6), then:
```bash
ros2 run lbr_dual_arm_pdz_bringup hardware_plan_executor_node "$SCRATCH_DIR"   # add --gripper if armed
```
or, equivalently, via the wrapper from a fresh terminal:
```bash
EXECUTOR=hardware_plan_executor_node \
  ~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh \
  ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 "$SCRATCH_DIR"
```
(the wrapper form re-runs Phase 6's patch too — fine if `$SCRATCH_DIR` is fresh and unused, but
prefer the direct `hardware_plan_executor_node "$SCRATCH_DIR"` call here since Phase 6 already
patched it).

**Watch the printed startup banner** — confirm it says `log_dir = $SCRATCH_DIR`, not the
original plan dir, before the arm moves. Ask the user to watch the pickup approach specifically
(the only segments this feature actually changed) and call out immediately if it looks off.

---

## Phase 8 — wrap-up

Once the run finishes (or is stopped), ask the user how it went, and record with them (not just
in this protocol, but as a note back to whoever maintains the docs) anything that didn't match
this protocol's expectations — especially: reprojection error magnitude, whether the corrected
approach paths looked smooth, whether the `--capture-depth` frames reconstructed into a
usable point cloud (Phase 8b of the viewpoint-planner protocol), and the real fixture
displacement they measured/suspect vs. what `fixture_pose_correction.json` reported. That
comparison is the actual validation this whole feature has been waiting for.
