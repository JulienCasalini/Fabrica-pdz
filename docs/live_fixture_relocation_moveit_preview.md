# Live fixture relocation — MoveIt/RViz motion preview (no rig, no camera)

Visualise the fixture-**scan motion** (approach + near/far orbit) in RViz without the KUKA
rig, the `vision` container, RealSense, or ArUco. Runs the *real* planning path —
`half_circle_waypoints` → `solve_look_at_flange_pose` → `ArmPlanner.plan_to_flange_pose`
(`move_group`, OMPL/RRTConnect, `plan_only`) — so it reproduces reachability / wrist-
singularity outcomes (e.g. the dead-centre orbit `NO_IK_SOLUTION` blocker,
`live_fixture_relocation_session_2026-09-05_handoff.md` §4) for offline iteration.

## Mock == live (planning inputs)

The tool shares its planning inputs with `scan_fixture.run_single_arm_scan` — not copies:

- **Viewpoint geometry** (`ORBIT_HEIGHT_M`, orbit radii, standoff, `ARM_TO_CAM_ID`) is
  imported from `fixture_relocation_scan/scan_config.py`, the single source both paths use.
- **Scanning-arm start** = the robot's **actual current `/lbr_dual_arm/joint_states`** (read
  once at startup), exactly as live plans (`start_state.is_diff = True`). Never a zero/home
  config. Later segments chain: segment N starts at segment N-1's planned end (live gets
  this for free by executing each move on the real robot between plans).
- **Idle arm** is pinned at `plan_inputs.first_joint_waypoint(motion.pkl, other_role)` — the
  same config live drives it to via `park_other_arm` — so `move_group`'s collision world
  matches. Injected as a start-state override because nothing moves the arm here.
- `ArmPlanner` tolerances left at shipped defaults.

Not reproduced: `JtcArmMotion._timed_waypoints` retiming (display uses a flat 0.1 s/wp), FRI
execution, and the measured board pose (orbit centred on the **nominal** board origin,
optionally shifted by `--board-offset-xy`).

## One-time: SRDF finger-collision fix (permanent)

`lbr_dual_arm_moveit_config/config/lbr_dual_arm.srdf.xacro` now disables
`lbr_{one,two}_pdz_gripper_left_finger_link ↔ right_finger_link` (`reason="Default"`) —
without it the fingers overlap at the zero pose and **every** plan returns
`MoveItErrorCode 99999`. Replaces the runtime `apply_planning_scene` ACM workaround (handoff
7.1). `lbr_dual_arm_moveit_config`'s install is a symlink to `src/`, so **no colcon rebuild**
— just start `move_group` fresh so it reloads the SRDF.

(`move_group_ns.launch.py` needed a one-off `colcon build --packages-select
lbr_dual_arm_pdz_bringup` the first time — it was added to `src/` but never installed.)

## Launch

Each in its own terminal, ROS 2 Humble + `franka_ros2_ws` overlay sourced first.

```bash
# 1. robot_state_publisher (publishes /lbr_dual_arm/robot_description) + mock ros2_control
#    + joint_state_broadcaster + joint_trajectory_controller -> real /lbr_dual_arm/joint_states.
#    move_group_ns and RViz both need robot_description on a topic; move_group_ns does NOT
#    start an RSP, so this must be up first.
ros2 launch lbr_dual_arm_bringup mock.launch.py

# 2. namespaced move_group (serves /lbr_dual_arm/{compute_ik,move_action,...})
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=mock

# 3. RViz — start AFTER step 1. The bundled config/moveit.rviz already has a MotionPlanning
#    display on Move Group Namespace lbr_dual_arm; the launch remaps display_planned_path
#    into that namespace. Nothing to configure by hand.
ros2 launch lbr_dual_arm_moveit_config moveit_rviz.launch.py
```

## Run

Run the script under the `fabrica-kuka-pdz8` conda env (consistent numpy/scipy; the host
`/usr/bin/python3` has a broken numpy/scipy pairing):

```bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash

python3 ~/fixture-relocation-scan/tools/plan_and_display.py --arms hold --mode iterative
python3 ~/fixture-relocation-scan/tools/plan_and_display.py --mode full
python3 ~/fixture-relocation-scan/tools/plan_and_display.py --board-offset-xy 0.03,-0.02
```

`full` publishes one concatenated `DisplayTrajectory` per arm; `iterative` republishes
(growing) after each viewpoint with a 1.5 s dwell. The end-of-run summary lists each
viewpoint `ok (N wp)` / `skip` (`skip` = no plan for that flange pose, usually IK).

## Parameters

| Flag | Default | Meaning |
|---|---|---|
| `--nominal-pose` | `…/plumbers_block_new_3/fixture/nominal_world_pose.json` | board origin (per-arm base frame) |
| `--motion-pkl` | `…/plumbers_block_new_3/motion.pkl` | idle-arm parked config (`first_joint_waypoint`) |
| `--extrinsics-yaml` | `$CAMERA_EXTRINSICS_YAML` or `~/Masterthesis-vision/config/camera_extrinsics_realsense.yaml` | `T_flange_cam` for the look-at |
| `--arms` | `hold,move` | which arms |
| `--mode` | `full` | `full` \| `iterative` |
| `--robot-name` | `lbr_dual_arm` | `move_group` / `joint_states` namespace |
| `--start-offset-m` | `0.10` | prepend one pre-scan standoff viewpoint at board centre ± this in x & y (hold −/−, move +/+); `0` disables it |
| `--board-offset-xy` | `0.0,0.0` | dx,dy added to nominal board origin (mock a relocated fixture) |

Hardcoded in `tools/plan_and_display.py` (see header): pre-scan corner signs per arm,
display dt (0.1 s, animation pacing only), `joint_states` startup wait (10 s), iterative
dwell (1.5 s), the `half_circle_waypoints` call shape (`n_per_radius` 3→`[1]` approach / 5
orbit, 150° span — matching `run_single_arm_scan`). Geometry constants come from
`scan_config.py`; base-frame / TCP-link / joint names / EE→TCP offset from
`arm_planner._ARM` / `_T_EE_TCP`.

## Code touched

- `lbr_dual_arm_moveit_config/config/lbr_dual_arm.srdf.xacro` — 2 `disable_collisions` lines.
- `fixture_relocation_scan/arm_planner.py` — `plan_to_flange_pose(role, T, start_q=None,
  other_arm_q=None)`. Start state is **always** `is_diff=True`; `start_q` / `other_arm_q`
  only add per-joint overrides on top of the monitored current state (never `is_diff=False`,
  never implicit zeros). `start_q=None, other_arm_q=None` ⇒ pure monitored state = the live
  scan's existing behaviour, unchanged.
- `fixture_relocation_scan/scan_config.py` — **new**. Shared orbit/viewpoint geometry
  (moved out of `scan_fixture.py`).
- `fixture_relocation_scan/plan_inputs.py` — **new**. `first_joint_waypoint(motion.pkl,
  role)` (moved out of `scan_fixture.py`'s `_first_joint_waypoint`).
- `fixture_relocation_scan/scan_fixture.py` — imports the two new modules; behaviour
  identical.
- `fixture_relocation_scan/tools/plan_and_display.py` — **new**.
