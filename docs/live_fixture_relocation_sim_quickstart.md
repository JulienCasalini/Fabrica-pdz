# Simulated scan motion — quickstart

Bring up the dual-arm KUKA in **mock hardware** (no rig, no camera, no physics) and watch
the live-fixture-relocation **scan motion** (pre-scan standoff → approach → near/far orbit)
plan and animate in RViz. Full reference: `live_fixture_relocation_moveit_preview.md`.

## One-time setup

- **SRDF finger-collision fix** is already in `lbr_dual_arm_moveit_config/config/lbr_dual_arm.srdf.xacro`
  (disables `lbr_{one,two}_pdz_gripper_left_finger_link ↔ right_finger_link`). Without it every
  plan returns `MoveItErrorCode 99999`. The package is symlink-installed, so no rebuild — just
  make sure `move_group` is started *fresh* (below) so it reloads the SRDF.
- `move_group_ns.launch.py` was added to `src/` but not installed — run once:
  `cd ~/franka_ros2_ws && colcon build --packages-select lbr_dual_arm_pdz_bringup`.
- The preview script runs under the **`fabrica-kuka-pdz8` conda env** (the host
  `/usr/bin/python3` has a broken numpy/scipy pairing).

## Launch

```bash
# Ctrl-C the current `joint_state_publisher` and the rviz you just started.

# --- terminal 1: RSP + mock control + joint_states (all under /lbr_dual_arm) ---
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_bringup mock.launch.py

# --- terminal 2: namespaced move_group ---
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=mock

# --- terminal 3: RViz (start it AFTER terminal 1 is up) ---
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 launch lbr_dual_arm_moveit_config moveit_rviz.launch.py

# --- terminal 4: the preview ---
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
python3 ~/fixture-relocation-scan/tools/plan_and_display.py --arms hold --mode iterative
```

## What you should see

- Terminal 1: `joint_state_broadcaster` and `joint_trajectory_controller` reach `active`.
- Terminal 2: `move_group` prints `You can start planning now!`; `/lbr_dual_arm/move_action`,
  `/lbr_dual_arm/compute_ik` advertised.
- Terminal 4: per viewpoint, `[hold] <label>: ok (N wp)` or `... SKIP (...)`, then
  `published DisplayTrajectory`. A `SUMMARY` table at the end.
- RViz: the arm animates through the planned path in the **Planned Path** display
  (`iterative` grows it one viewpoint at a time with a ~1.5 s dwell; `--mode full` shows the
  whole concatenated path at once). The scanning arm starts from the robot's **current**
  `joint_states`; the idle arm sits at its `motion.pkl` first waypoint.

## Common knobs

| Command | Effect |
|---|---|
| `--mode full` | one concatenated `DisplayTrajectory` per arm instead of step-by-step |
| `--arms hold,move` | both arms (default) |
| `--start-offset-m 0` | drop the pre-scan standoff viewpoint (first move goes straight to `approach`) |
| `--board-offset-xy 0.03,-0.02` | shift the (nominal) board origin — mock a relocated fixture |

## Known issue — wild joint-space motions (future work)

The planned paths currently fling the arm through large, ugly joint-space excursions between
viewpoints. Causes not yet addressed here:

- **No path smoothing / short-cutting** on the RRTConnect output, and no joint-space cost —
  the planner returns the first collision-free path it finds.
- **Redundant-DOF branch hopping**: consecutive viewpoints can land on very different iiwa7
  elbow configurations (the KDL IK ignores the seed for the null-space), so a small Cartesian
  step becomes a big joint step.
- The display uses a flat `0.1 s`/waypoint (`DISPLAY_DT_S`) — it is **not** the real retiming;
  `jtc_arm_motion._timed_waypoints` (CommandGuard-safe velocity/accel bounds + rest-to-rest
  blend) is what shapes the trajectory actually sent to the rig, and is not exercised here.

To be tackled later: seeded/consistent IK across the orbit, planner path simplification, and
possibly a joint-space or manipulability cost. Tracked with the orbit-geometry work in
`live_fixture_relocation_session_2026-09-05_handoff.md` §4.
