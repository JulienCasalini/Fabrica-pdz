# Corrected-pickup IK review quickstart

Use this guide to inspect and choose corrected fixture-pickup IK goals in MoveIt/RViz.
The review phase is **plan-only**: it calls MoveIt's planning action with `plan_only=true`
and publishes `DisplayTrajectory`; it never calls the execution action or commands either
robot.

The normal live Step-3 script enables this review by default. It starts RViz automatically,
then shows one ranked candidate at a time. The displayed trajectory starts at the saved
nominal pickup joint endpoint from `motion.pkl` and ends at the candidate corrected grasp.

## Important behavior

- `y` / `yes`: accept the displayed candidate for that pickup.
- `n` / `no`: reject it and plan/display the next ranked candidate.
- Rejecting all candidates fails closed. Nothing is patched or executed.
- A selection file is hash-bound to the original `motion.pkl`; the patcher regenerates and
  FK-validates the selected candidate before writing a patched plan.
- The full script reviews all five pickups. `--pickup hold:2` is only a focused diagnostic
  review and its resulting selection file must **not** be used to patch the complete plan.

## Mock / offline review

Start these in separate terminals. They run mock ros2_control and MoveIt; no camera, robot
hardware, grippers, or execution node is involved.

```bash
# Terminal 1: mock robot state + controllers
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_bringup mock.launch.py
```

```bash
# Terminal 2: namespaced MoveIt in mock mode
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=mock
```

```bash
# Terminal 3: RViz (the reviewer publishes to /lbr_dual_arm/display_planned_path)
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_moveit_config moveit_rviz.launch.py
```

```bash
# Terminal 4: interactive plan-only review
cd ~/Fabrica-pdz
source ~/miniconda3/etc/profile.d/conda.sh
conda activate fabrica-kuka-pdz8
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash

python -m planning.tools.review_fixture_pickup_ik \
  --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \
  --assembly-dir assets/fabrica/plumbers_block \
  --correction logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/fixture_pose_correction.json \
  --out /tmp/plumbers_block_new_3_approved_ik.json
```

`--out` must name a path that does not already exist. The correction file must be valid,
non-empty JSON produced by the current scan; do not reuse a correction from another scan.

For a one-pickup diagnostic, append `--pickup hold:2`. To test the decision flow without ROS
or RViz, add `--no-moveit --decisions /path/to/decisions.json`, where the JSON is an array
such as `["reject", "accept"]`.

## Live run

Bring up the real rig first. The scan host is needed for steps 01/02; MoveIt is needed for
the review; grippers are needed only when actually executing a grasp.

```bash
# Terminal A: RealSense host
cd ~/Masterthesis-vision
scripts/launch_host_realsense.sh
```

```bash
# Terminal B: hardware control
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_bringup hardware.launch.py
```

```bash
# Terminal C: namespaced MoveIt
source /opt/ros/humble/setup.bash
source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py \
  mode:=hardware use_cartesian_impedance:=true
```

```bash
# Terminal D: only for a real grasp/execution
source ~/gripper/ros2/servo_gripper/setup_gripper_env.sh
ros2 launch servo_gripper dual_grippers.launch.py
```

Run the two lock-on scans, then Step 3:

```bash
cd ~/Fabrica-pdz
scripts/live_fixture_relocation/01_left_hold_lockon.sh --plan plumbers_block_new_3
scripts/live_fixture_relocation/02_right_move_lockon.sh --plan plumbers_block_new_3

# RViz is launched automatically if it is not already running.
# Review each displayed goal with y/n; the final execution gate remains separate.
scripts/live_fixture_relocation/03_corrected_plan.sh \
  --plan plumbers_block_new_3 --gripper --yield
```

The review happens after the board-pose correction gate and before patching. It is still
plan-only even though the surrounding Step-3 script later offers a separately confirmed
hardware execution.

## Flags

| Command | Flag | Effect |
|---|---|---|
| `03_corrected_plan.sh` | `--preview-moveit` | Enable the default MoveIt/RViz review. |
| `03_corrected_plan.sh` | `--no-preview-moveit` | Skip review and use legacy local IK selection; avoid for normal live use. |
| `03_corrected_plan.sh` | `--gripper` | Enables grippers only at the final executor stage. |
| `03_corrected_plan.sh` | `--yield` | Passes `--yield` to the FRI executor at the final stage. |
| reviewer | `--pickup ROLE:PART` | Review one pickup only; diagnostic only. |
| reviewer | `--no-moveit` | No ROS planning/RViz; decision-flow test only. |
| reviewer | `--decisions FILE` | Noninteractive accept/reject test JSON. |

`ZERO_YAW=1` remains an environment override for a noisy lock-on yaw estimate; it preserves
the measured translation but sets the correction yaw to zero before review and patching.
