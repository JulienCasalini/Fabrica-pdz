# Test protocol — first live run of the fixture-scanning **viewpoint planner** (`plumbers_block_new_3`)

**Audience: an agent running this together with the user, live, on the real KUKA/PDZ rig.**

This is the hardware protocol for the *planned-viewpoint* scan path, which replaces the
ad-hoc half-circle orbit (now deleted). The planning pipeline
(`fixture_scan/pipeline.py::run_full_plan`) is reached one of two ways:

- **in-process (primary):** `fixture_relocation_scan.scan_fixture --plan-viewpoints` in the
  container — parks the idle arm, runs the planner from the measured scanning-arm state,
  then scans. One command.
- **host two-step:** `fixture_scan.run_viewpoint_planner` on the host → `scan_program.json`
  → `fixture_relocation_scan.scan_fixture --scan-program` in the container. Same pipeline;
  also gives the `run_viewpoint_planner --rviz` funnel/marker preview.

Either way the planner publishes `table` + `mock_box` into the namespaced scene itself.
The estimated fixture box is **off by default** (`FIXTURE_SCAN_PUBLISH_FIXTURE_BOX=1` to
restore it) — the parts to pick sit inside its footprint, so a solid box there makes every
corrected-pickup goal / approach collide; the pipeline REMOVEs any stale box instead. It reuses the downstream half of the older protocol unchanged —
once `fixture_pose_correction.json` exists, hand off to
[`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md)
Phase 6 (patch the plan) onward.

Background: [`fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md`](fixture_scanning_viewpoint_planner_session_2026-09-06_handoff.md)
(what lives where, §7 = the collision-scene / base_link / live-intrinsics / execute work),
[`fixture_scanning_viewpoint_planner_implementation_plan.md`](fixture_scanning_viewpoint_planner_implementation_plan.md).

## Ground rules for the agent

Same as `live_fixture_relocation_test_protocol.md` "Ground rules" — read every **STOP** as a
hard gate, get the user's explicit go-ahead in their own words before each one, never merge
two STOPs, never infer consent from silence. In addition:

- The host planner (`run_viewpoint_planner`) does **not** move the scanning arm on its own —
  but with `--execute` it does, and it always needs the **idle arm parked first** (real
  motion). Treat any command that can move either arm as a STOP.
- Point-cloud capture is **diagnostic only**. With `--capture-depth` (Phase 6) the scan
  dwells at each viewpoint and dumps one raw depth frame to `<arm>_depth_capture/`; the
  host-side `tools/build_scan_cloud.py` (Phase 8b) turns those into `hold_pointcloud.ply`
  / `move_pointcloud.ply` / `both_pointcloud.ply` for eyeballing. **Nothing downstream
  reads the clouds** — `fixture_pose_correction.json` is still the only real output, and a
  missing/empty cloud is never a reason to fail the run.

---

## Phase 0 — pre-flight (agent alone, read-only, no robot/camera)

```bash
# 1. nominal pose export exists and is fresh (Fabrica-pdz)
ls -la ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture/nominal_world_pose.json
ls -la ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/motion.pkl

# 2. the namespaced move_group launch carries the mock/hardware scene publisher wiring
#    (rebuild if the installed copy predates the §7b change -- it was copy-installed):
grep -q publish_mock_scene_objects \
  ~/franka_ros2_ws/install/lbr_dual_arm_pdz_bringup/share/lbr_dual_arm_pdz_bringup/launch/move_group_ns.launch.py \
  && echo "move_group_ns launch OK" \
  || (cd ~/franka_ros2_ws && colcon build --packages-select lbr_dual_arm_pdz_bringup --symlink-install)

# 3. offline funnel is sane (no ROS)
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
cd ~/fixture-relocation-scan
python3 -m fixture_scan.run_viewpoint_planner --arm hold --geometry-only
python3 -m fixture_scan.run_viewpoint_planner --arm move --geometry-only
for t in tests/test_fixture_scan_*.py tests/test_depth_decode.py \
         tests/test_scan_cloud_backproject.py tests/test_build_scan_cloud_smoke.py; do
  python3 "$t" | tail -1
done
```

Expect: both funnels `>= ~40` scored survivors (currently hold 60 / move 58); every offline
check passes — 15 viewpoint-planner (`test_fixture_scan_*`: geometry 6, selection/ordering
5, scan_program 2, static_scene 2) + 5 depth-decode + 6 backproject + 2 cloud-smoke. The
new `static_scene` check also confirms `fixture_scan/mock_scene_objects.yaml` still matches
the bringup copy. Report a one-line summary, then involve the user.

---

## Phase 1 — STOP: robot ready?

Confirm with the user, in this session: arms powered, `hardware.launch.py` (or the rig's
normal bring-up) up in `mode:=hardware`, both `joint_trajectory_controller`s active,
`/lbr_dual_arm/joint_states` publishing, and **they are at the e-stop watching the arms**.

```bash
timeout 5 ros2 topic hz /lbr_dual_arm/joint_states
ros2 control list_controllers -c /lbr_dual_arm/controller_manager   # both JTCs 'active'
```

---

## Phase 2 — STOP: camera pipeline

Ask the user to bring up the RealSense drivers + rectification for both wrist cameras (a
separate process — don't guess the command). Then, read-only:

```bash
for t in image_rect camera_info; do
  timeout 5 ros2 topic hz /realsense_1/camera/color/$t
  timeout 5 ros2 topic hz /realsense_2/camera/color/$t
done
# aligned depth (only needed for the Phase 6 --capture-depth clouds; not for the correction)
for cam in realsense_1 realsense_2; do
  timeout 5 ros2 topic hz /$cam/camera/aligned_depth_to_color/image_rect
  timeout 5 ros2 topic hz /$cam/camera/aligned_depth_to_color/camera_info
done
```

The four `color/*` topics must report a rate. The planner reads intrinsics live from
`.../color/camera_info` by default (`--intrinsics-source auto`); if a camera's `camera_info`
is silent it falls back to `config/camera_intrinsics_realsense.yaml` with a warning — decide
with the user whether that's acceptable for this run or to fix the camera first.

The `aligned_depth_to_color/*` topics are only for the inspection point clouds. If they're
silent, ask the user to relaunch the RealSense drivers with `align_depth.enable:=true`, or
just run Phase 6 without `--capture-depth` — the correction does not depend on them.

---

## Phase 3 — STOP: namespaced move_group + planning scene

Ask the user to start the namespaced move_group **against hardware**:

```bash
ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=hardware use_cartesian_impedance:=true
#   wait for "You can start planning now!"
```

Confirm move_group is serving (read-only):

```bash
ros2 service list | grep -E '/lbr_dual_arm/(compute_ik|compute_fk|check_state_validity|apply_planning_scene)'
ros2 action list  | grep -E '/lbr_dual_arm/(move_action|execute_trajectory)'
```

The planner publishes `table` + `mock_box` + `fixture_scan_fixture` into the namespaced
scene at plan time (Phase 4 / Phase 6), so `mode:=hardware` gets the same collision world
as `mode:=mock` even though `publish_mock_scene_objects.py` is not running. Nothing is in
the scene yet at this point — it appears when the planner runs.

**The scan now runs on the HOST (amended Phase 6)** — the container check below only
matters if you are deliberately using a container path. The host has direct visibility of
all four services and every topic; nothing container-side to verify.

**Only if Phase 6 will use a container path** (`--plan-viewpoints` / container
`--scan-program`), the four services must be reachable **from inside the `vision`
container**, and — the check the first live run showed is insufficient — **topic data**
must actually cross too:

```bash
docker exec vision bash -lc '
  source /opt/ros/humble/setup.bash
  ros2 service list | grep -E "/lbr_dual_arm/(compute_ik|compute_fk|check_state_validity|apply_planning_scene)"
  timeout 5 ros2 topic echo --once /lbr_dual_arm/joint_states >/dev/null && echo "topic data OK" || echo "NO topic data (see failure modes: ipc=private + FastDDS SHM)"'
```

If either fails, run the scan on the host (amended Phase 6) — the default.

Optional RViz: `moveit_rviz.launch.py`, add a **PlanningScene** display on
`/lbr_dual_arm/monitored_planning_scene` and a **MarkerArray** on
`/lbr_dual_arm/fixture_scan/debug_markers`.

---

## Phase 4 — STOP: park the idle arm + generate the scan program (`--arm hold`)

**Skip Phase 4 + Phase 5 if Phase 6 will use `--plan-viewpoints`** (path A) — that plans in
the container and there is no `scan_program.json` to stage or host RViz preview. Do Phase 4
+ 5 for the host two-step (path B), or whenever you want the `--rviz` funnel/marker
preview before committing to motion.

`run_viewpoint_planner` does **not** move the scanning arm here (no `--execute`) and it
does **not** park the idle arm — it *pins* the idle arm in the collision world from
`motion.pkl`. **You must park the idle arm yourself first**,
exactly as the container's `scan_fixture.park_other_arm` would, and the scanning arm must
already be roughly pointing its wrist camera at the fixture (jog/teleop). Confirm both with
the user, then:

**Idle-arm park pose** (`motion.pkl` first waypoint for `plumbers_block_new_3`, same for
either arm — this is what `scan_fixture.park_other_arm` → `first_joint_waypoint` resolves to):

| Joint | A1 | A2 | A3 | A4 | A5 | A6 | A7 |
|---|---|---|---|---|---|---|---|
| **deg** | 0.0 | 11.46 | 0.0 | −91.67 | 0.0 | 76.87 | 0.0 |
| **rad** | 0.0 | 0.2 | 0.0 | −1.6 | 0.0 | 1.3416 | 0.0 |

For a `--arm hold` scan the idle arm is `move`; for `--arm move` it is `hold`. **Future
automation:** a supervised run may plan the idle arm to this pose automatically — plan it
**through move_group** (dense, collision-checked, acceleration-continuous) and stream it
slowly, exactly as `park_other_arm` / the executor's `move_arm_to_joints` do; never send a
raw rest-to-rest joint goal (it can trip a cabinet protective stop). Still a STOP — the user
confirms the idle arm is parked and the scanning-arm camera is on the fixture before the
planner runs. Re-derive the numbers if `motion.pkl` changes:
`python3 -c "from fixture_relocation_scan.plan_inputs import first_joint_waypoint; import numpy as np; print(np.degrees(first_joint_waypoint('<motion.pkl>', 'move')))"`.

```bash
# host, conda fabrica-kuka-pdz8, ROS humble + franka_ros2_ws sourced
cd ~/fixture-relocation-scan
FIXDIR=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture
python3 -m fixture_scan.run_viewpoint_planner --arm hold \
  --out $FIXDIR/scan_program_hold.json --rviz
```

No scanning-arm motion here (no `--execute`). Read back to the user:
- funnel line `survivors (scored) N` and `IK-feasible / selected / ordered`;
- `static scene ['table', 'mock_box'] ... apply_planning_scene OK` — verify both in RViz
  against the real cell, especially that `mock_box` lines up with the plumber's-block
  workpiece on the table (it is now a real planning obstacle, not just a mock stand-in);
- `fixture box 'fixture_scan_fixture' REMOVE from planning scene ... OK` (default; the box
  is disabled. With `FIXTURE_SCAN_PUBLISH_FIXTURE_BOX=1` instead: `... apply_planning_scene
  OK` and check it in RViz against the real fixture position);
- `intrinsics from live realsense_1 camera_info (...)` (or the YAML-fallback warning);
- the sanity line `viewpoint N planned TCP z=... FK(lbr_one_pdz_gripper_tcp) z=...` — the two
  numbers must match to a few mm; if not, **stop** (FK link / frame mismatch).

**STOP** on any of: `TRAJECTORY GENERATION FAILED`, `< 5` selected viewpoints, the fixture
box visibly in the wrong place, or the sanity numbers diverging.

---

## Phase 5 — STOP: preview the trajectory in RViz (no motion)

(Host two-step only — with `--plan-viewpoints` there is no pre-motion preview; the STOP is
the user watching the first viewpoint moves in Phase 6.)

`--rviz` (Phase 4) already published a `DisplayTrajectory` on
`/lbr_dual_arm/display_planned_path` (or animate a written program with no move_group:
`python3 ~/fixture-relocation-scan/tools/plan_and_display.py --scan-program
$FIXDIR/scan_program_hold.json`). In RViz enable **MotionPlanning → Planned Path → Loop
Animation** and walk the user through it: does the scanning arm sweep the viewpoints without
going near the fixture, the other arm, the table, or a wrist singularity? Get an explicit
"the path looks safe to run" before Phase 6.

> **TODO — the hardware RViz preview recipe is not worked out yet (2026-09-06 run).**
> On hardware the standalone `run_viewpoint_planner --rviz` / `plan_and_display.py` +
> `moveit_rviz.launch.py` combination did **not** give a usable preview (latched topics
> gone by the time RViz subscribed; no clean way to point RViz at live robot state). It
> should be as easy as the mock four-terminal pipeline (handoff §4 Terminals B + C:
> `move_group_ns.launch.py` + `moveit_rviz.launch.py`) — i.e. **start the exact same RViz
> pipeline as `mode:=mock`, just fed by the real `/lbr_dual_arm/joint_states` instead of
> the mock controllers** (the hardware bring-up already publishes real robot state and RSP;
> move_group is already up from Phase 3). Nail down a copy-paste recipe (which launch, which
> displays, how the planner's latched DisplayTrajectory/MarkerArray survive to a
> late-joining RViz) and replace this note. Until then Phase 5 may be waived by the user,
> falling back to the Phase 6 first-motion watch as the gate (as with path A).

(Optional dry rehearsal of the *motion* with the arm still clear: `--execute` streams the
same path through `/lbr_dual_arm/execute_trajectory`. On hardware this **is real motion** —
only do it if the user wants a rehearsal pass and treats it as Phase 6.)

---

## Phase 6 — STOP: run the scan (`--arm hold`, real motion)

> **Amended 2026-09-06 after the first live run.** The `vision` container **cannot** run the
> scan (no topic data across `ipc=private`; `~/Fabrica-pdz` is a stale unmounted image copy
> — see "Failure modes seen on hardware"). **Run the scan on the HOST** in
> `fabrica-kuka-pdz8`. `fixture_relocation_scan.scan_fixture` + deps import fine there, the
> camera / move_group / JTC topics are all directly visible, and outputs land in the real
> `$FIXDIR` that Phase 8/8b read. The container paths (A/B/C below) are kept only for a rig
> where the container *is* wired correctly.

### Pre-flight for every scan run (host) — closes the two failure modes seen live

1. **Regenerate `scan_program_<arm>.json` immediately before the scan** (Phase 4), from the
   scanning arm's *final* pose. `--scan-program` replays viewpoint 0's lead-in verbatim from
   the Phase-4 `q_current`; if the arm moved since, that first setpoint is a step → protective
   stop (both arms + controller_manager down). Then verify `viewpoints[0].trajectory[0]` (deg)
   == live `joint_states` for that arm to << 1°.
2. **If the arms were hand-moved** (manual park, jog to aim the camera) since the JTC last
   commanded them: **cycle the `joint_trajectory_controller`** so its held `desired`
   re-latches to `actual` —
   ```bash
   ros2 control set_controller_state joint_trajectory_controller inactive
   ros2 control set_controller_state joint_trajectory_controller active
   ```
   then verify, for **both** arms, `state.desired` ≈ `joint_states` (≤ ~1°). A stale
   `desired` makes the first goal step `desired` at goal-accept → the KUKA cabinet's
   internal Cartesian tracking monitor latches an immediate Level-1 stop, no matter how
   small the planned move. (`jtc_arm_motion.py` is now a thin subclass of
   `lbr_dual_arm_pdz_bringup.plan_executor_node.PlanExecutor` — reuses its
   `_send_arm_path` / `_timed_waypoints` / `_run_goal` verbatim, seam-anchored on the last
   commanded config / seeded from `state.desired` — but it can only anchor on a `desired`
   that is not stale.)
3. Don't touch the arms between the pre-flight and the run.

### The scan (host, `--scan-program`)

```bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
source /opt/ros/humble/setup.bash && source ~/franka_ros2_ws/install/setup.bash
cd ~/fixture-relocation-scan
FIXDIR=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture
python3 -m fixture_relocation_scan.scan_fixture --arm hold \
  --scan-program $FIXDIR/scan_program_hold.json \
  --nominal-pose $FIXDIR/nominal_world_pose.json \
  --motion-pkl   ~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/motion.pkl \
  --out-dir      $FIXDIR \
  --capture-depth --dwell-s 0.75
```

`--capture-depth` (default on whenever the arm moves; `--dwell-s 0.75` lets the FRI
cartesian-impedance controller settle) holds still at each viewpoint and writes one raw
depth `frame_NNN.npz` + `color_NNN.png` to `$FIXDIR/hold_depth_capture/` (+ `manifest.json`).
RGB is saved by default (`--no-save-color` to skip). It does not change the board-pose path
or add a failure mode — a missing depth stream just logs `no depth frame ... skipping
capture` and continues. `--jtc-time-scale N` (≥1) slows every JTC segment — a margin for
the first seam if `state.desired` can't be made fresh. Optional no-motion pre-check, one
frame at the current pose: `... scan_fixture --arm hold --capture-only-current`.

Watch the log: each move should print `seam anchor = last commanded config ... no seam
step`. `blending oversized jump before waypoint N (... +1.7 deg)` warnings are normal —
`_timed_waypoints` stretching the impedance-drift seam over ~60 ms. **STOP** and re-do the
pre-flight if you see `seam anchor = measured pose` + a drift warning (stale `desired`), or
any protective stop.

User watches the arm the whole time, hand on the e-stop. After it completes, read
`hold_board_pose.json`'s `T_base_board` + `reproj_err_px` (expect ≲ 1 px), and the frame
count in `hold_depth_capture/manifest.json` (`n_frames`, expect one per non-lead-in
viewpoint). Clouds are built later, on the host (Phase 8b) — do not block on them.
**STOP** before the other arm.

### Container paths (only if the `vision` container is correctly wired for this rig)

<details><summary>A. in-process <code>--plan-viewpoints</code> · B. host two-step <code>--scan-program</code> · C. motion-only rehearsal</summary>

**A.** `docker exec vision ... scan_fixture --arm hold --plan-viewpoints --nominal-pose … --motion-pkl … --out-dir … --capture-depth --dwell-s 0.75` — parks the idle arm, plans in-process from the post-park state, scans. Needs move_group services **and topic data** reachable from inside the container.
**B.** Phase 4 on the host → `scan_program_hold.json`, stage into the container, `docker exec vision ... scan_fixture --arm hold --scan-program $FIXDIR/scan_program_hold.json …`.
**C.** `run_viewpoint_planner --arm hold --rviz --execute` (host) — rehearsal only, no `hold_board_pose.json`.
</details>

---

## Phase 7 — STOP: repeat for `--arm move`

Re-point the `move` wrist camera at the fixture, then re-run Phase 6 with `--arm move`
(host `--scan-program`). Because you just hand-jogged `move`, **cycle the
`joint_trajectory_controller`** (Phase 6 pre-flight step 2) and confirm `state.desired` ≈
`joint_states` for **both** arms before running — then **regenerate
`$FIXDIR/scan_program_move.json`** (Phase 4 `--arm move`) and verify its
`viewpoints[0].trajectory[0]` == live `lbr_two` joints. Keep `--capture-depth --dwell-s
0.75`; frames + `color_*.png` go to `$FIXDIR/move_depth_capture/`. Same gates. The
scan itself parks the *hold* arm (`park_other_arm`).

---

## Phase 8 — STOP: combine → `fixture_pose_correction.json`

Once both `hold_board_pose.json` and `move_board_pose.json` exist. **Do NOT run
`scan_fixture --both`** — despite the "once both poses exist" framing it re-scans *both
arms* (real motion) and only then combines. Combine the existing poses directly (host, no
motion):

```bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
cd ~/fixture-relocation-scan
FIXDIR=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture
python3 - <<'PY'
import json, numpy as np, os
from fixture_relocation_scan.scan_fixture import combine_into_correction
FIX = os.environ.get("FIXDIR") or os.path.expanduser(
    "~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture")
def res(arm):
    d = json.load(open(f"{FIX}/{arm}_board_pose.json"))
    return {"T_base_board": np.array(d["T_base_board"], float),
            "reproj_err_px": d["reproj_err_px"],
            "pose_path": f"{FIX}/{arm}_board_pose.json",
            "cloud_path": f"{FIX}/{arm}_pointcloud.ply"}
out = combine_into_correction(res("hold"), res("move"), f"{FIX}/nominal_world_pose.json", FIX)
c = json.load(open(out)); print(out)
print(f"dx={c['dx_m']*1000:+.1f} mm  dy={c['dy_m']*1000:+.1f} mm  dyaw={np.degrees(c['dyaw_rad']):+.2f} deg")
PY
```

Also read back the **per-arm** deltas (hold vs move should agree to a few mm / <~0.5°) — a
large disagreement means one arm's board pose is untrustworthy. **STOP** — the user judges
whether the combined `dx_m` / `dy_m` / `dyaw_rad` is physically plausible for how far the
fixture actually moved before anything is patched.

---

## Phase 8b — build the inspection point clouds (host, no robot, not on the critical path)

Only if Phase 6/7 ran with `--capture-depth`. Purely diagnostic — this produces nothing the
patch step consumes, so a failure here never blocks Phase 9.

The `.npz` frames must be visible on the **host** at `$FIXDIR/{hold,move}_depth_capture/`
(if the container wrote them to a path that isn't the host's `$FIXDIR`, `docker cp` them
across first). Then, on the host:

```bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate fabrica-kuka-pdz8
cd ~/fixture-relocation-scan
FIXDIR=~/Fabrica-pdz/logs/kuka_pdz8_cm_aruco/plumbers_block_new_3/fixture
python3 tools/build_scan_cloud.py --fixture-dir $FIXDIR
```

Default pipeline per frame: drop invalid + clip to [0.05, 1.2] m → pinhole backproject with
the frame's own `K_depth` → uniform downsample (every 5th point) → transform into the arm
base frame; then per arm concatenate all frames and voxel-downsample at 3 mm. Writes into
`$FIXDIR`:

- `hold_pointcloud.ply` — every hold-arm frame, `lbr_one` base frame
- `move_pointcloud.ply` — every move-arm frame, `lbr_two` base frame
- `both_pointcloud.ply` — all frames from both arms, `move` shifted into `hold`'s base by
  the nominal base-to-base offset

Open them in MeshLab / CloudCompare (or `--view` under the `bagviz` conda env, which has a
working Open3D). Read `*_pointcloud_meta.json` `n_points_final` + per-frame `dt_sync_s` to
the user — a `dt_sync_s` above ~0.05 s means depth and flange pose were poorly synced for
that frame and its slice of the cloud will be smeared. Opt-in extras if a cloud looks
noisy: `--median-blur 5`, `--roi`, `--sor`.

---

## Phase 9 — hand off

`fixture_pose_correction.json` is the same artifact the old orbit path produced. Continue
with [`live_fixture_relocation_test_protocol.md`](live_fixture_relocation_test_protocol.md)
**Phase 6** (patch the plan) onward — nothing downstream of the correction file changes.

---

## Known gaps to note in the run log

- **Point-cloud scanning: diagnostic only, not validated on hardware yet.** `--capture-depth`
  + `tools/build_scan_cloud.py` are coded and offline-tested (`docs/fixture_scan_depth_capture_plan.md`
  §9) but have never run against a real depth stream. The clouds feed nothing downstream —
  if the frames or the reconstruction look wrong, note it and move on; the correction is
  unaffected.
- **`mock_box` is now a real hardware obstacle.** The planner publishes `table` + `mock_box`
  (`fixture_scan/mock_scene_objects.yaml`, a copy of the bringup YAML) into the scene on
  hardware too, so `mode:=hardware` matches `mode:=mock`. `mock_box` is the plumber's-block
  workpiece stand-in at `base_link [0.0545, 0.02, 0.15]`; if the real workpiece is absent
  or moved it is a phantom obstacle — verify its placement in RViz (Phase 3/4).
- **In-process planning from the container (`--plan-viewpoints`) is new** and depends on the
  namespaced move_group services being reachable over DDS from inside `vision` (Phase 3
  check). If it stalls or the services aren't visible, fall back to the host two-step.
- **Radius / elevation / marker-px band** in `config.py` is still the wide 2026-09-06 set
  ([0.30, 0.65] m / [35°, 82°]); a data-driven re-tune is pending (handoff §5 item 3).

## Failure modes seen on hardware

- **`vision` container can't receive topic *data* from the host (2026-09-06).** `net=host`
  but `ipc=private` + FastDDS default SHM transport → discovery works (`ros2 topic list`,
  the Phase 3 service-list check both pass) but **no samples arrive** — `joint_states`,
  camera streams, everything; the in-container scan just hangs. Fix that works:
  `export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/fastdds_udp_only.xml` (that UDP-only
  profile already exists in the container) before any `ros2` / `scan_fixture` call. The
  Phase 3 check is insufficient — it only lists services, never calls one or echoes a
  topic. **Add a real data check:** `ros2 topic echo --once /lbr_dual_arm/joint_states`
  from inside the container.
- **`~/Fabrica-pdz` inside `vision` is a stale image copy, not a mount (2026-09-06).** Only
  bind mount is `Masterthesis-vision → /workspace/MasterThesis`. In-container `~` = `/root`;
  `/root/Fabrica-pdz/…` is a Sep-5 snapshot on the overlay fs with **no `scan_program_*.json`**
  and any scan outputs written there are invisible to the host and lost on `docker rm`. The
  Phase 6 path-A/B commands as written (`~/Fabrica-pdz/…`, `FIXDIR=~/Fabrica-pdz/…`) **do
  not work against this container.** Workarounds: run `scan_fixture` on the **host** in
  `fabrica-kuka-pdz8` (all imports + CLI + extrinsics resolve; no DDS boundary — used for
  the 2026-09-06 hold run), or restart `vision` with `-v /home/pdzuser/Fabrica-pdz:/root/Fabrica-pdz`
  + `-v` the host `fixture-relocation-scan` + `--ipc=host`.
- **Last viewpoint self-collided during execution, planning had passed it (2026-09-06 hold
  run).** 8-viewpoint program (`ordered [175, 154, 172, 187, 192, 198, 145, 127]`); the arm
  reached viewpoints 1–7 (7 board poses, 7 depth frames, `reproj_err_px` 0.85) then the
  move into the **8th** viewpoint (ordered id `127`, segment `6→7`, planned clean as
  `straight_line`) aborted on a self-collision at execution time. So the planner's
  discrete `/check_state_validity` + straight-line interpolation can still pass a segment
  that self-collides (swept-volume gap between check points, or an IK branch at the goal
  that grazes another link / the parked idle arm). The run still produced
  `hold_board_pose.json` — **7/8 viewpoints is not a run failure** (board pose is the
  deliverable) — but note it and, if it recurs, tighten the segment collision check
  (denser interpolation / swept check) or drop the offending viewpoint.
- **Stale lead-in in `--scan-program` crashed BOTH arms (2026-09-06 move run).**
  `scan_fixture.py` (`--scan-program` branch, ~L287–291) streams
  `program.viewpoints[0].trajectory` **verbatim** via `move_arm_to_joints`. That
  trajectory's first waypoint is the scanning arm's `q_current` **as measured at
  `run_viewpoint_planner` (Phase 4) time** — it is *not* re-planned from the live pose at
  scan time. If the scanning arm is moved between Phase 4 and the scan (a re-jog, or a long
  gap), the JTC's first setpoint is a step jump from the real pose → protective stop →
  and since this rig runs **one combined dual-arm JTC**, that drop takes **both arms** and
  the controller_manager down ("No controllers are currently loaded"). The `--arm hold`
  run avoided it only because that arm was untouched between its Phase 4 and its scan.
  **Rule: regenerate `scan_program_<arm>.json` immediately before the scan, from the arm's
  final jogged pose, and do not move the scanning arm afterwards.** Verify before running:
  `viewpoints[0].trajectory[0]` (deg) must match live `joint_states` for that arm to well
  under a degree. Fix worth making: have the `--scan-program` executor re-plan the vp-0
  lead-in from the live measured state (or hard-abort with a clear message when
  `‖q_live − traj[0]‖` exceeds a small tolerance) instead of streaming a stale start.
- **Goal-seam setpoint step tripped a KUKA cabinet-internal safety stop (2026-09-06 move
  run, 2nd attempt).** With the lead-in mismatch above fixed (regenerated program,
  `traj[0]` matched live `joint_states` to 0.001°), a small first-viewpoint move still
  latched an *immediate* Level-1 safety stop on both arms. Root cause is **inside the KUKA
  controller, below ROS, and not suppressable from the ROS side**: when the combined JTC
  accepts a goal it jumps `desired` to trajectory point 0 in one control cycle. The scan
  executor (`jtc_arm_motion.py`) anchored point 0 on the *freshly measured* pose; under the
  cabinet's own `CARTESIAN_IMPEDANCE_CONTROL` overlay each arm sits ~1–2° off its last
  commanded config, so that anchor is a one-cycle reference step the cabinet's Cartesian
  tracking-performance / path-deviation monitor reads as a fault. `plan_executor_node.py`
  solved this on 2026-09-01 with `--seam-anchor commanded` (anchor point 0 — both arms — on
  the previous commanded 14-vector, fall back to measured past `REANCHOR_MAX_DRIFT_RAD`);
  the port had dropped it. **First hand-port fix (2026-09-06) did NOT hold** — a partial
  re-implementation kept diverging and still stopped. **Fix that landed:** `jtc_arm_motion.py`
  is now a **thin subclass of `lbr_dual_arm_pdz_bringup.plan_executor_node.PlanExecutor`**
  (importable because the scan runs on the host) that **reuses `_send_arm_path` /
  `_timed_waypoints` / `_run_goal` verbatim** — no copy to drift. `__init__` sets only the
  attributes those methods read (`_combined`, `_seam_anchor="commanded"`,
  `_tolerate_goal_tol`, `_time_scale`, …) and seeds `_last_commanded_positions` from the
  JTC's live `state.desired` so the **first** goal also anchors on what the controller is
  really holding. `scan_fixture.py` gained `--jtc-time-scale` (≥1, slows every segment).
  **Operational rule this exposes: do NOT hand-move the arms after the JTC last commanded
  them.** A handguide/manual park does not move the JTC's `desired`; it goes stale, and the
  next goal steps `desired` → the same cabinet-internal stop, no matter how faithful the
  executor code is. If you must reposition, jog then **deactivate+reactivate
  `joint_trajectory_controller`** (`ros2 control set_controller_state joint_trajectory_controller
  inactive` then `active`) so it re-latches `desired = actual`, then regenerate the program.

## Run log

- **2026-09-06 — `--arm hold`, host execution (path B).** Phases 0–5 green
  (`scan_program_hold.json`, 8 vp, `config_sha 5ac033ba0429`, FK TCP-z sanity matched at
  0.191 m). Phase 5 RViz preview waived. Scan run on the host (container blockers above).
  Result: viewpoints 1–7 reached, 8th (id 127) self-collision abort; `hold_board_pose.json`
  `T_base_board` t=`[0.0964, 0.4278, −0.0321]` m (lbr_one base), `reproj_err_px` **0.85**;
  `hold_depth_capture/` 7 frames, all `dt_sync_s` < 0.02 s, `depth_median` 0.29–0.36 m.
  Next: manual retract of the `hold` arm, then Phase 7 `--arm move`.
- **2026-09-06 — `--arm move`, first attempt: ABORTED, both arms + controller_manager
  down.** Phase 4 `--arm move` generated `scan_program_move.json` (8 vp, ordered
  `[160, 168, 189, 194, 198, 192, 187, 130]`, FK TCP-z sanity 0.204 m, 2-opt 4.622→4.312,
  all 8 `straight_line`). ~25 min gap; `move` arm re-jogged toward the fixture. Scan launch
  streamed the stale vp-0 lead-in (`traj[0]` = Phase-4 `q_current`
  `[-0.71, 11.08, 1.25, -91.66, 0.48, 76.87, 0.06]` deg) → step jump → protective stop →
  combined dual-arm JTC + controller_manager down. See the "stale lead-in" failure mode
  above. Recovery: re-bring-up hardware, re-verify Phases 1 + 3, re-jog `move`, **regenerate
  `scan_program_move.json`**, run the scan with no arm motion in between.
- **2026-09-06 — `--arm move`, 2nd attempt: ABORTED, both arms, KUKA cabinet safety stop.**
  Hardware re-brought-up, Phases 1 + 3 re-verified green, `move` re-jogged, program
  regenerated (`q_current` `[-35.2, 43.2, 2.4, -72.7, 0.5, 51.0, -1.1]` deg; 8 vp ordered
  `[160, 194, 189, 192, 198, 187, 195, 130]`; 2-opt 4.441→3.339; FK sanity 0.203 m; all 8
  `straight_line`; lead-in 8 wp). Guard check passed — `viewpoints[0].trajectory[0]` vs
  live `lbr_two` joints max diff **0.001°**. Scan launched; a small first-viewpoint move
  latched an immediate Level-1 safety stop on both arms → goal-seam setpoint step (see the
  failure mode above). **Fix applied**: seam anchor ported into `jtc_arm_motion.py` +
  `--jtc-time-scale`. Next attempt: re-bring-up, don't hand-jog `move` right before launch
  (leave it where the JTC holds it), consider `--jtc-time-scale 2` for the first seam.
- **2026-09-06 — `--arm move`, 3rd attempt: SUCCESS.** After the hand-port was replaced by
  the `PlanExecutor` subclass AND the `joint_trajectory_controller` was cycled
  (deactivate/reactivate) so `state.desired == actual` on both arms (verified <=0.002 deg),
  the scan ran all 8 viewpoints with **no safety stop**. Every goal logged `seam anchor =
  last commanded config ... no seam step`; `_timed_waypoints` stretched the ~1.7-2 deg
  impedance-drift seams over 56-66 ms. `move_board_pose.json` t=`[0.097, -0.414, 0.013]` m
  (lbr_two base), `reproj_err_px` **0.80**; `move_depth_capture/` 7 depth `.npz` + 7 RGB
  `color_*.png`, all `dt_sync_s` <= 0.039 s. One `All-NaN slice` RuntimeWarning, no frame lost.
- **2026-09-06 — Phase 8 combine.** `scan_fixture --both` re-scans both arms (does NOT read
  the existing JSONs) -- combined the existing poses directly via `combine_into_correction`
  instead. `fixture_pose_correction.json`: **dx -3.3 mm, dy +6.8 mm, dyaw +0.26 deg**.
  Per-arm agreement tight: hold `(-3.6, +7.8, +0.29 deg)` vs move `(-3.0, +5.9, +0.23 deg)`.
  Awaiting the user's plausibility call before Phase 9. **Protocol fix needed:** Phase 8's
  `--both` command should combine existing board poses, not trigger a full re-scan.
