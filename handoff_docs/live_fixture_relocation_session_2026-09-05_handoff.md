# Live fixture relocation — first hardware run, session handoff (2026-09-05)

Attempted to run [`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md)
for the first time against the real dual-arm KUKA/PDZ rig, plan `plumbers_block_new_3`.
Got through Phase 3 (frame-chain sanity, clean). **Phase 4 (single-arm scan with motion) is
not passing yet** — the scan's motion layer had never run end-to-end and needed a substantial
rewrite (done, per the user's instruction to reuse `fri_cartesian_impedance_plan_executor_node`'s
structure). Current blocker: some orbit waypoints have no IK solution.

Companion docs: [`live_fixture_relocation_handoff.md`](live_fixture_relocation_handoff.md),
[`live_fixture_relocation_quickstart.md`](live_fixture_relocation_quickstart.md),
[`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md).
**Several statements in those three are now wrong — see "Docs that need updating" at the end.**

---

## 1. What the rig actually is (correcting the design docs)

- **Control:** the KUKA Sunrise cabinets run **proprietary FRI `CARTESIAN_IMPEDANCE_CONTROL`**,
  `client_command_mode: position`. ROS streams **joint-position** setpoints to the **combined
  14-joint `joint_trajectory_controller`** under `/lbr_dual_arm` — identical command path to
  `lbr_dual_arm_pdz_bringup`'s `fri_cartesian_impedance_plan_executor_node`.
  - `hardware.launch.py` is the **correct** control bringup. `joint_trajectory_controller` +
    `joint_state_broadcaster` active is expected.
  - The repo's own `cartesian_impedance_lbr_{one,two}` effort controllers and
    `cartesian_impedance.launch.py` are **NOT used** on this rig.
  - Phase 7 executor is `fri_cartesian_impedance_plan_executor_node`.
- **`scan_fixture.py` runs inside the `vision` docker container**, which:
  - is `--net=host` but `IpcMode=private` (separate `/dev/shm`);
  - has **no `~/Fabrica-pdz` bind mount** (only `~/Masterthesis-vision -> /workspace/MasterThesis`);
  - has **no `~/fixture-relocation-scan`** unless `docker cp`'d in;
  - is where `move_group` / `joint_trajectory_controller` / `joint_states` are **remote** (host side).

---

## 2. Step-by-step: what was run and what happened

### Phase 0 — pre-flight (read-only) — PASS
| Check | Result |
|---|---|
| `logs/.../plumbers_block_new_3/fixture/nominal_world_pose.json` | present, Sep 4 22:42, newer than `markers.json` — fresh |
| `docker ps --filter name=vision` | up |
| `docker cp ~/fixture-relocation-scan vision:/workspace/…` + `python3 -c import fixture_relocation_scan.scan_fixture` | OK |
| `tools/run_corrected_plan.sh` | present, executable |
| `ros2 pkg executables lbr_dual_arm_pdz_bringup \| grep plan_executor` | `plan_executor_node`, `hardware_plan_executor_node`, `fri_cartesian_impedance_plan_executor_node`, `variable_impedance_plan_executor_node` |
| `motion.pkl`, `fixture/pickup.json`, `assets/fabrica/plumbers_block`, `Masterthesis-vision/config/camera_extrinsics_realsense.yaml` | all present |

### Phase 1 — robot bringup — PASS
- User launched `ros2 launch lbr_dual_arm_bringup hardware.launch.py` (cartesian impedance, proprietary FRI).
- `timeout 6 ros2 topic hz /left/ee_pose` / `/right/ee_pose` → steady **30.0 Hz** both.

### Phase 2 — camera pipeline — PASS (after container restart)
- `vision` container had **died** between Phase 0 and here (`Exited (137)`, `finishedAt 2026-09-05T15:27:18Z`). User restarted it. `docker cp` of the scan package + inputs redone.
- Host-side `ros2 topic hz` on `/realsense_*/camera/color/{image_rect,camera_info}` → **no data** (foreshadowed the DDS issue, §3).
- **From inside the container:** all four topics ~30 Hz — the check that matters (that is where `scan_fixture.py` reads them).

### Phase 3 — `--report-only` frame-chain sanity (NO motion) — PASS
Env fixes needed first:
- **No `Fabrica-pdz` mount in container** → staged inputs with `docker cp` into `/root/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/{fixture/nominal_world_pose.json, fixture/markers.json, fixture/pickup.json, motion.pkl}` so the protocol's `~/…` paths resolve.
- **`--extrinsics-yaml` default (`~/Masterthesis-vision/...` → `/root/...`) does not exist in container** → pass `--extrinsics-yaml /workspace/MasterThesis/config/camera_extrinsics_realsense.yaml`.

Command (hold arm, camera hand-jogged to see the board):
```
docker exec vision bash -lc 'source /opt/ros/humble/setup.bash && source /opt/thesis-venv/bin/activate
  cd /workspace/fixture-relocation-scan
  python3 -m fixture_relocation_scan.scan_fixture --arm hold --report-only \
    --nominal-pose ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/nominal_world_pose.json \
    --extrinsics-yaml /workspace/MasterThesis/config/camera_extrinsics_realsense.yaml'
```
- **1st run:** `T_base_board` translation `[0.080, 0.299, 0.004]` vs nominal `[0.100, 0.420, -0.025]` → **12.3 cm planar / -31° yaw / 9.4° tilt**, reproj 0.87 px. **Garbage** — the impedance controller had aborted mid-motion, so the tracker read a stale/invalid robot pose. (reproj was low because the ArUco *image* solve is fine; the error was in `T_base_flange`.)
- **2nd run (control settled):** `T_base_board` translation `[0.100, 0.413, 0.002]`, rotation ≈ Rz(90°). Deltas: **planar 0.7 cm, dz +2.7 cm, yaw +0.6°, tilt 3.4°**, reproj 0.82 px. **Frame chain sound.** (A later run at a better viewpoint: planar 0.7 cm, dz +0.5 cm.)

Lesson baked into the protocol already ("STOP if reprojection large OR position looks physically wrong"): also **re-run after any controller abort** before trusting a scan.

### Phase 4 — single-arm scan (real motion) — NOT PASSING

The scan's motion path had **never executed** (`live_fixture_relocation_handoff.md` §5: "No end-to-end run yet"). Bugs surfaced and were fixed in this order:

| # | Symptom | Cause | Fix |
|---|---|---|---|
| 1 | `ModuleNotFoundError: No module named 'src'` | `cd`'d into scan pkg hides Masterthesis-vision `src` | `PYTHONPATH=/workspace/MasterThesis:$PYTHONPATH` |
| 2 | `No module named 'rclpy'` | `export PYTHONPATH=…` *overwrote* the ROS entry | append, not replace |
| 3 | `RuntimeError: Context.init() must only be called once` | `rclpy.init()` called in both `main()` and `run_single_arm_scan()` | **patch:** `if not rclpy.ok(): rclpy.init()`; teardown only `if <no motion backend>` |
| 4 | patched file "not taking" | `docker cp SRC vision:/workspace/fixture-relocation-scan` **nests** into an existing dir | `docker exec vision rm -rf …` before every `docker cp` |
| 5 | `KeyError: 'move'` in `_compute_fk` | `park_other_arm` passed scan keys `hold/move` to the client that wanted `left/right` | mapped (then obsoleted by #6) |
| 6 | Arms never move; both `target_frame` topics dead; process hangs | **`scan_fixture.py` was built on `CartesianImpedanceDualArmClient`**, which drives the repo's effort-based `cartesian_impedance_lbr_*` controller (`.../target_frame`). That controller is **not running and not used** on this rig. | **Rewrite the motion layer** (below), per the user. |
| 7 | `move_group` absent → `compute_fk service not available` | not launched | user launched it |
| 8 | Namespaced service missing; `/lbr_dual_arm/compute_fk` had no server | stock `move_group.launch.py` lands the node in the **global** namespace; `ROS_NAMESPACE` doesn't help (MoveIt sets the node ns explicitly) | **new `move_group_ns.launch.py`** — `PushRosNamespace("lbr_dual_arm")` + `tf`/`tf_static` remapped to global |
| 9 | `JtcArmMotion.__init__` hangs on "waiting for initial /joint_states" | container `IpcMode=private` → Fast DDS SHM can't cross to host; 69 Hz `/lbr_dual_arm/joint_states` never arrives (low-rate topics leak via UDP, high-rate don't) | **`FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/fastdds_udp_only.xml`** (UDP-only transport) in the container's scan env. After: joint_states ~59 Hz, JTC action, `compute_ik/fk`, `move_action`, cameras all reachable |
| 10 | `look_at_pose` `ValueError: cannot normalize a near-zero vector` | straight-down look-at → `up_hint` ∥ `view_dir` | **fix:** fall back to `[1,0,0]` then `[0,1,0]` |
| 11 | Hold arm swept to a contorted config (`A1 32°→144°`, wrist flip) → **cabinet protective stop** | `compute_ik` (KDL, ignores seed for the redundant DOF) returned a wild branch; `JtcArmMotion` joint-lerped straight to it — **no path planning** | **Rewrite:** plan every scanning-arm move with `move_group` (§below); user: "assume space above z=0.175 is free, plan with STOMP or direct" (no STOMP pipeline configured → OMPL/RRTConnect) |
| 12 | `MoveItErrorCode 99999` (= `FAILURE`) on **every** plan, even trivial joint goals | **gripper finger self-collision**: SRDF has `disable_collisions` for finger↔base but **not** `lbr_one_pdz_gripper_left_finger_link` ↔ `right_finger_link`; at joint 0 they overlap → every start state invalid | **RESOLVED 2026-09-06:** permanent `disable_collisions` (`reason="Default"`) for both finger pairs in `lbr_dual_arm.srdf.xacro` (lines 233/277). Runtime `apply_planning_scene` workaround retired. |
| 13 | Planning referenced the **flange** (`lbr_one_link_ee`); gripper dipped below the table | user: "0.175 is the gripper tip — reference the TCP" | `arm_planner` now uses groups `arm_one`/`arm_two` (tip `lbr_one_pdz_gripper_tcp`); look-at flange pose is mapped to the TCP by `_T_EE_TCP` (Rz(-90°), +0.1355 m Z, from URDF); `min_tcp_z_m = 0.19` floor (fingertip end ~15 mm past TCP) |
| 14 | Approach pose planned to *behind* the arm | `half_circle_waypoints(..., n_per_radius=1)` → `np.linspace(a,b,1)` returns `a` (span edge), not the centre bearing | call with `n_per_radius=3`, take `[1]` |
| 15 | **CURRENT BLOCKER:** ~4–6 of 10 orbit waypoints fail to plan | `compute_ik` → `-31 NO_IK_SOLUTION` for the **dead-centre** waypoints (bearing −90°: camera looking horizontally back at the board from the arm's own side = wrist singularity). Edge waypoints (±75°) plan fine. Widening orientation tol (3°→20°), attempts (10→20), time (5→8 s), raising `ORBIT_HEIGHT_M` 0.15→0.35 all helped only partially. | **Not resolved** — see §4. |

---

## 3. The motion-layer rewrite (done)

`scan_fixture.py` no longer imports `CartesianImpedanceDualArmClient`. New flow per scanning-arm
viewpoint: **`ArmPlanner.plan_to_flange_pose()` → `JtcArmMotion.move_arm_to_joints()`**.

### New files in `~/fixture-relocation-scan/fixture_relocation_scan/`

- **`jtc_arm_motion.py`** — `JtcArmMotion`. Port of `lbr_dual_arm_pdz_bringup/plan_executor_node.py`
  (`FriCartesianImpedancePlanExecutor` / `PlanExecutor`), which the container can't import.
  Reproduces: `_timed_waypoints()` (per-joint velocity ×0.3 and central-diff accel ×0.3 ceilings on
  the med7 limits, rest-to-rest measured→target blend so `CommandGuard` never sees an oversized
  jump, quintic accel points), the **combined 14-joint `FollowJointTrajectory` goal** to
  `/lbr_dual_arm/joint_trajectory_controller` with the idle arm pinned to its measured
  `/joint_states`, `GOAL_TOLERANCE_VIOLATED` tolerated on every segment. `move_arm_to_joints()`
  accepts a single 7-vector **or an (N,7) path** (planner output).
  *Keep the ported bounds in sync with `plan_executor_node.py` if it changes.*

- **`arm_planner.py`** — `ArmPlanner`. `MoveGroup` action (`/lbr_dual_arm/move_action`), `plan_only`,
  OMPL/RRTConnect. `plan_to_flange_pose(role, T_base_flange)`:
  - maps flange pose → TCP pose via `_T_EE_TCP`;
  - raises if `TCP z < min_tcp_z_m` (default 0.19);
  - position (sphere, `pos_tol_m`) + orientation (`ang_tol_rad`, currently 20°) constraint on
    `lbr_{one,two}_pdz_gripper_tcp`, group `arm_{one,two}`;
  - returns the planned joint path as (N,7).

- **`arm_ik.py`** — `ArmIk` via `/lbr_dual_arm/compute_ik`. Written during an earlier iteration,
  **no longer used by `scan_fixture.py`** (planner subsumes it). Kept on disk.

### Changed files

- **`fixture_relocation_scan/scan_fixture.py`** — motion backend swapped to `JtcArmMotion` +
  `ArmPlanner`; `rclpy` init/shutdown guards; "point at nominal" now uses the **same oblique
  own-side geometry as the orbit** (`half_circle_waypoints(...)[1]`), not a top-down pose; new
  module const `ORBIT_HEIGHT_M = 0.35` (was hardcoded 0.15) used for approach + orbit; new
  `--robot-name` arg; module docstring updated.
- **`fixture_relocation_scan/look_at_pose.py`** — degenerate `cross(up_hint, view_dir)` fallback.
- **`~/franka_ros2_ws/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/launch/move_group_ns.launch.py`**
  — NEW. Namespaced `move_group` bringup.

### Nothing changed in

`Fabrica-pdz` (except this doc), `Masterthesis-vision`, `plan_executor_node.py` / the executors.

---

## 4. Current blocker & options (pick one, then finish Phase 4)

**Dead-centre orbit waypoints (bearing −90° for `hold`, +90° for `move`) have no IK solution** —
camera looking horizontally back at the board from the arm's own side is a wrist singularity for
the iiwa7. Edge waypoints are fine.

Options, roughly in order of preference:

1. **Accept a partial orbit.** `run_single_arm_scan`'s orbit loop already `continue`s past a
   `plan_to_flange_pose` failure. 5–6 good viewpoints per arm is plenty for `average_pose()`.
   Lowest effort — just run it and see how many succeed. (The board pose is already solid from
   lock-on alone; the orbit is only there to average and, eventually, build a cloud — and the
   cloud is unbuilt anyway, depth backprojection still unwired.)
2. **Reshape the arc to avoid dead-centre.** In `scan_fixture.py`'s `half_circle_waypoints(...)`
   calls, drop `half_span_deg` from the 150° default to ~80–90° **and** offset the centre bearing
   away from −90°/+90° (e.g. bias toward +X so the camera always looks somewhat across the table).
   `half_circle_waypoints` currently centres on `_ARM_SIDE_BEARING_DEG`; would need a bearing-offset
   param or a small rewrite.
3. **Raise `ORBIT_HEIGHT_M` further** (0.45–0.55) so every viewpoint is more top-down (steeper
   look angle eases the wrist). Was mid-sweep (`ORBIT_HEIGHT_M × half_span_deg` vs IK feasibility)
   when this handoff was requested. Watch the `min_tcp_z` floor stays satisfied (it does at 0.35).
4. **Longer KDL IK timeout.** `kinematics.yaml` sets `kinematics_solver_timeout: 0.005`. Bumping
   to ~0.05 and/or switching to `trac_ik` would crack the marginal poses — but needs a
   `lbr_dual_arm_moveit_config` change + `move_group` relaunch.

Recommended: **option 1 for the first real run**, revisit 2/3 later.

---

## 5. Exact state of the world right now

Running:
- `hardware.launch.py` (host) — FRI + `joint_trajectory_controller` + `joint_state_broadcaster` active.
- **namespaced `move_group`** (host): `ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=hardware use_cartesian_impedance:=true` — serves `/lbr_dual_arm/{compute_ik,compute_fk,move_action}`.
- `vision` container — up. Has: `/workspace/fixture-relocation-scan` (latest, flat), `/root/Fabrica-pdz/logs/.../{fixture/*.json, motion.pkl}`, `/workspace/fastdds_udp_only.xml`.
- User's RealSense driver pipeline — up.

~~Runtime state that is **lost on `move_group` restart** and must be re-applied:~~
- ~~**ACM diff** allowing `lbr_{one,two}_pdz_gripper_left_finger_link` ↔ `right_finger_link`~~
  ~~(via `/lbr_dual_arm/apply_planning_scene`). Without it every plan fails `99999`.~~
  **RESOLVED 2026-09-06** — the finger-pair `disable_collisions` is now permanent in
  `lbr_dual_arm_moveit_config/config/lbr_dual_arm.srdf.xacro` (lines 233 / 277, `reason="Default"`).
  No runtime `apply_planning_scene` step is needed any more. Verified this session: the SRDF
  lines are present; the moveit-preview doc and `scan_config.py` refactor both rely on it.

Robot:
- After the last cabinet protective stop the **hold (lbr_one) arm was left in a contorted config**
  (`≈[100°, 42°, 59°, 55°, -97°, 68°, 45°]`). **Move it back to a safe/home config before
  re-running Phase 4** (user's teleop, or a direct joint move to the `arm_one` SRDF `transport`
  group-state `A2=0.4363, A4=1.5707, rest 0`). Do not plan *from* the contorted state until it's
  verified collision-free.

`fastdds_udp_only.xml` (in the container at `/workspace/fastdds_udp_only.xml`):
```xml
<?xml version="1.0" encoding="UTF-8" ?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <transport_descriptors>
      <transport_descriptor><transport_id>udp_transport</transport_id><type>UDPv4</type></transport_descriptor>
    </transport_descriptors>
    <participant profile_name="udp_only" is_default_profile="true">
      <rtps><userTransports><transport_id>udp_transport</transport_id></userTransports>
        <useBuiltinTransports>false</useBuiltinTransports></rtps>
    </participant>
  </profiles>
</dds>
```

---

## 6. How to resume Phase 4

```bash
# 0. host: confirm control + namespaced move_group up
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
ros2 control list_controllers -c /lbr_dual_arm/controller_manager      # jtc + broadcaster active
ros2 node list | grep /lbr_dual_arm/move_group

# 1. host: gripper-finger ACM exemption -- NO LONGER NEEDED (2026-09-06).
#    Permanent SRDF disable_collisions in lbr_dual_arm.srdf.xacro (lines 233/277).
#    Just restart move_group after pulling; no apply_planning_scene step.

# 2. USER: jog / move the hold arm out of the post-crash contorted config to a safe home.

# 3. container: sync the package + inputs (dest must not pre-exist -> rm -rf first)
docker exec vision rm -rf /workspace/fixture-relocation-scan
docker cp ~/fixture-relocation-scan vision:/workspace/fixture-relocation-scan
#   (nominal_world_pose.json / motion.pkl already staged under /root/Fabrica-pdz/... ; re-copy if the container was restarted)

# 4. container: run the hold-arm scan  (real motion -- person on the e-stop)
docker exec -it vision bash -lc '
  source /opt/ros/humble/setup.bash && source /opt/thesis-venv/bin/activate
  export PYTHONPATH=/workspace/MasterThesis:$PYTHONPATH
  export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/fastdds_udp_only.xml
  cd /workspace/fixture-relocation-scan
  python3 -m fixture_relocation_scan.scan_fixture --arm hold \
    --nominal-pose ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/nominal_world_pose.json \
    --motion-pkl   ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/motion.pkl \
    --extrinsics-yaml /workspace/MasterThesis/config/camera_extrinsics_realsense.yaml \
    --out-dir      ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture'
```
Then `--arm move`, then `--both` (Phase 5) → `fixture_pose_correction.json`; review `dx_m/dy_m/dyaw_rad`
(Phase 3's clean report was ~0.7 cm planar / ~0.6° yaw, so expect small). Phases 6–7 unchanged, execute
with `fri_cartesian_impedance_plan_executor_node`.

---

## 7. Future / permanent fixes (currently runtime workarounds)

1. **SRDF:** add `<disable_collisions link1="lbr_one_pdz_gripper_left_finger_link"
   link2="lbr_one_pdz_gripper_right_finger_link" reason="Default"/>` (and `lbr_two_`) to
   `lbr_dual_arm_moveit_config/config/lbr_dual_arm.srdf.xacro`, rebuild. Removes the runtime ACM step.
2. **`vision` container:** bind-mount `~/Fabrica-pdz` and `~/fixture-relocation-scan`, and either
   run it `--ipc=host` **or** bake `FASTRTPS_DEFAULT_PROFILES_FILE=/…/fastdds_udp_only.xml` into its
   env. Removes the `docker cp` staging, the path overrides, and the DDS workaround.
3. **`move_group_ns.launch.py`:** fold into the documented bringup for this feature (or add a
   `namespace` arg upstream so a wrapper isn't needed).
4. **Orbit geometry:** resolve §4 (partial orbit accepted, or arc reshaped, or IK solver tuned).
5. **Docs that need updating:**
   - `live_fixture_relocation_test_protocol.md` Phase 1 names `hardware.launch.py` only — add the
     **namespaced `move_group`** requirement, the **gripper-finger ACM** step, the container
     **`FASTRTPS` / `PYTHONPATH` / `--extrinsics-yaml`** env, and "re-run report-only after any
     controller abort".
   - `live_fixture_relocation_quickstart.md` / `..._handoff.md` describe motion via
     `CartesianImpedanceDualArmClient` — now it's `arm_planner` (`move_group`) + `jtc_arm_motion`
     (`joint_trajectory_controller`). The "only file that can move the robot" is still
     `scan_fixture.py`, but via those two modules.
   - Both assume `~/Fabrica-pdz` is reachable inside the `vision` container — it is not.
6. **`look_at_pose.FLANGE_TO_FINGERTIP_M = 0.1505`** vs URDF flange→`pdz_gripper_tcp` = 0.1355
   (grasp centre; the ~15 mm difference is TCP→fingertip-end). `_T_EE_TCP` in `arm_planner.py`
   uses the URDF 0.1355; the `min_tcp_z_m = 0.19` floor accounts for the extra 15 mm. Consistent,
   but worth a single source of truth.
