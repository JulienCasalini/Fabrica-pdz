# shellcheck shell=bash
# Shared implementation for the live-fixture-relocation run scripts.
#   01_left_hold_lockon.sh   -> frlr_run_lockon hold left
#   02_right_move_lockon.sh  -> frlr_run_lockon move right
#   03_corrected_plan.sh     -> frlr_run_corrected   (combine -> patch -> play)
# Sourced, never executed directly.
#
# Source of truth for the flow: docs/live_fixture_relocation_quickstart.md
# and docs/live_fixture_relocation_session_2026-09-07_handoff.md.
#
# ---------------------------------------------------------------------------
# Rig bring-up these scripts assume is ALREADY running (host, one term each):
#   A  cd ~/Masterthesis-vision && scripts/launch_host_realsense.sh
#   B  ros2 launch lbr_dual_arm_bringup hardware.launch.py
#   C  ros2 launch lbr_dual_arm_pdz_bringup move_group_ns.launch.py mode:=hardware use_cartesian_impedance:=true
#   D  scripts/live_fixture_relocation/00_start_grippers.sh     # start once, leave running
# 01 / 02 need A B C.  03 (play) needs A B C, plus D when WITH_GRIPPER=1.
# 01/02/03 detect an already-running D and just use it (frlr_gripper_start); they
# only launch/kill their own gripper node as a fallback if D isn't up yet.
# ---------------------------------------------------------------------------

[[ -n "${_FRLR_LIB:-}" ]] && return 0
_FRLR_LIB=1

# ---------------------------------------------------------------- config (env-overridable)
PLAN="${PLAN:-plumbers_block_new_3}"
LOG_ROOT="${LOG_ROOT:-$HOME/Fabrica-pdz/logs/kuka_pdz8_cm_aruco}"
FAB_DIR="${FAB_DIR:-$HOME/Fabrica-pdz}"
SCAN_DIR="${SCAN_DIR:-$HOME/fixture-relocation-scan}"
FRANKA_WS="${FRANKA_WS:-$HOME/franka_ros2_ws}"
CONDA_ENV="${CONDA_ENV:-fabrica-kuka-pdz8}"
CONDA_SH="${CONDA_SH:-$HOME/miniconda3/etc/profile.d/conda.sh}"
GRIPPER_ENV="${GRIPPER_ENV:-$HOME/gripper/ros2/servo_gripper/setup_gripper_env.sh}"

LOG_DIR_ABS="$LOG_ROOT/$PLAN"
LOG_DIR_REL="logs/kuka_pdz8_cm_aruco/$PLAN"     # relative to FAB_DIR, for planning CLIs
FIX="$LOG_DIR_ABS/fixture"
MOTION="$LOG_DIR_ABS/motion.pkl"
RUN_DIR="$FIX/relocation_runs"

JTC_TIME_SCALE="${JTC_TIME_SCALE:-4}"           # scan_fixture --jtc-time-scale; 4 = safety margin for the idle-arm park (1 tripped a protective stop mid-park)
EXEC_TIME_SCALE="${EXEC_TIME_SCALE:-1}"         # corrected-plan executor --time-scale; 1 = plan nominal, raise for a gentler first pass
ASSEMBLY_DIR="${ASSEMBLY_DIR:-assets/fabrica/plumbers_block}"
ROS_RUN_CORRECTED_PLAN="${ROS_RUN_CORRECTED_PLAN:-$FRANKA_WS/src/lbr_fri_ros2_stack/lbr_demos/lbr_dual_arm/lbr_dual_arm_pdz_bringup/tools/run_corrected_plan.sh}"
ROBOT_NS="${ROBOT_NS:-lbr_dual_arm}"
SEAM_TOL_DEG="${SEAM_TOL_DEG:-1.0}"             # stale-lead-in guard threshold
ASSUME_YES="${ASSUME_YES:-0}"                   # 1 -> auto-approve every review gate
ZERO_YAW="${ZERO_YAW:-0}"                       # 1 -> zero dyaw after combine (keep dx/dy)
LOCKON_N_VIEWPOINTS="${LOCKON_N_VIEWPOINTS:-7}" # 01/02: drive at least this many sampled viewpoints, not just vp0 (capped to however many the planner produced)
WITH_GRIPPER="${WITH_GRIPPER:-0}"              # 1 -> executor --gripper (needs term D)
YIELD_EXECUTOR="${YIELD_EXECUTOR:-0}"          # 1 -> FRI executor --yield
PREVIEW_MOVEIT="${PREVIEW_MOVEIT:-1}"          # 1 -> RViz plan-only IK goal review (default)
INTERACTIVE_MOVEIT="${INTERACTIVE_MOVEIT:-0}"  # 1 -> prompt y/n per pickup candidate; default 0 auto-accepts the top-ranked candidate

TS="$(date +%Y%m%d_%H%M%S)"

# ---------------------------------------------------------------- pretty output
# frlr_say renders a text progress bar whenever the message leads with a "[i/N] " step
# marker (every step announcement in this file already does), so the six 03-script steps /
# five 01-02-script steps show visible overall progress with no per-callsite changes needed.
frlr_say() {
  local msg="$*"
  if [[ "$msg" =~ ^\[([0-9]+)/([0-9]+)\] ]]; then
    local i="${BASH_REMATCH[1]}" n="${BASH_REMATCH[2]}" width=24
    local filled=$(( i * width / n ))
    local bar; bar="$(printf '%*s' "$filled" '' | tr ' ' '#')"
    bar+="$(printf '%*s' $((width - filled)) '' | tr ' ' '.')"
    printf '\n\033[1;36m== [%s] step %s/%s (%d%%)  %s\033[0m\n' "$bar" "$i" "$n" $((i * 100 / n)) "$msg"
  else
    printf '\n\033[1;36m== %s\033[0m\n' "$msg"
  fi
}
frlr_ok()   { printf '\033[1;32mOK  \033[0m %s\n' "$*"; }
frlr_warn() { printf '\033[1;33mWARN\033[0m %s\n' "$*"; }
frlr_err()  { printf '\033[1;31mERR \033[0m %s\n' "$*" >&2; }
frlr_die()  { frlr_err "$*"; exit 1; }

frlr_gate() {
  local msg="$1"
  if [[ "$ASSUME_YES" == "1" ]]; then
    frlr_warn "GATE auto-approved (ASSUME_YES=1): $msg"
    return 0
  fi
  printf '\n\033[1;35m>>> REVIEW GATE: %s\033[0m\n' "$msg"
  local ans=""
  read -r -p "    type 'yes' to continue, anything else aborts: " ans || true
  [[ "$ans" == "yes" ]] || frlr_die "aborted at review gate"
}

frlr_start_log() {
  mkdir -p "$RUN_DIR"
  LOGFILE="$RUN_DIR/${1}_${TS}.log"
  exec > >(tee -a "$LOGFILE") 2>&1
  frlr_say "$1   plan=$PLAN   $(date -Is)"
  echo "log     : $LOGFILE"
  echo "log-dir : $LOG_DIR_ABS"
}

frlr_env() {
  frlr_say "env: conda:$CONDA_ENV + ROS humble + $FRANKA_WS"
  set +eu
  # shellcheck disable=SC1090
  source "$CONDA_SH"; conda activate "$CONDA_ENV"
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  # shellcheck disable=SC1090
  source "$FRANKA_WS/install/setup.bash"
  set -eu
  # ROS setup prepends its PYTHONPATH, which otherwise leaves ~/.local ahead of
  # the Conda site-packages added by Python.  Keep user-site fallback packages,
  # but make the versions pinned in this environment win (notably trimesh:
  # ~/.local has 3.23.x without the installed manifold3d backend).
  local conda_site="$CONDA_PREFIX/lib/python$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')/site-packages"
  export PYTHONPATH="$conda_site${PYTHONPATH:+:$PYTHONPATH}"
  export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
  echo "  python: $(command -v python3)"
  if python3 -c 'import rclpy, scipy, numpy, trimesh; assert "manifold" in trimesh.boolean.engines_available' 2>/dev/null; then
    frlr_ok "rclpy + scipy + numpy + trimesh/manifold import OK"
  else
    frlr_warn "python deps import failed -- is '$CONDA_ENV' the right env?"
  fi
}

frlr_start_moveit_preview() {
  [[ "$PREVIEW_MOVEIT" == "1" ]] || return 0
  if ros2 node list 2>/dev/null | grep -qx '/rviz2'; then
    frlr_ok "RViz already running for the plan-only IK review"
    return 0
  fi
  frlr_say "start MoveIt/RViz for corrected-pickup goal review  (NO MOTION)"
  local rviz_log="$RUN_DIR/moveit_rviz_${TS}.log"
  ( ros2 launch lbr_dual_arm_moveit_config moveit_rviz.launch.py >"$rviz_log" 2>&1 ) &
  local rviz_pid=$!
  echo "$rviz_pid" > "$RUN_DIR/moveit_rviz_${TS}.pid"
  sleep 2
  kill -0 "$rviz_pid" 2>/dev/null || frlr_die "RViz did not start; see $rviz_log"
  frlr_ok "RViz started (pid $rviz_pid); log: $rviz_log"
}

frlr_source_ros_only() {   # re-source for the executor shell (03 play step)
  set +eu
  [[ "$WITH_GRIPPER" == "1" ]] && { [[ -f "$GRIPPER_ENV" ]] && source "$GRIPPER_ENV" || frlr_warn "gripper env not found: $GRIPPER_ENV"; }
  # shellcheck disable=SC1090
  source "$FRANKA_WS/install/setup.bash"
  set -eu
}

# ---------------------------------------------------------------------------
# gripper node lifecycle -- by default assumes the gripper nodes are already
# running (started once, manually, via 00_start_grippers.sh in their own
# terminal) and just checks for them. Only falls back to launching its own
# copy -- and only then killing it on exit -- if neither node is up yet.
# Launching a fresh copy per run script while a previous one is still holding
# the serial ports is what causes the "Device or resource busy" failures.
# ---------------------------------------------------------------------------
GRIPPER_PID=""

frlr_gripper_running() {   # 0 if /left or /right gripper_controller node is already up
  ros2 node list 2>/dev/null | grep -qE '^/(left|right)/gripper_controller$'
}

frlr_gripper_start() {
  frlr_say "check dual grippers (servo_gripper)"
  set +eu
  if [[ -f "$GRIPPER_ENV" ]]; then
    # shellcheck disable=SC1090
    source "$GRIPPER_ENV"
  else
    frlr_warn "gripper env not found: $GRIPPER_ENV"
  fi
  set -eu
  if frlr_gripper_running; then
    frlr_ok "gripper node(s) already running -- using them as-is (not starting/stopping)"
    return 0
  fi
  frlr_warn "no gripper node found running -- launching one for this script (run scripts/live_fixture_relocation/00_start_grippers.sh yourself beforehand to avoid this)"
  mkdir -p "$RUN_DIR"
  local griplog="$RUN_DIR/grippers_${TS}.log"
  ( ros2 launch servo_gripper dual_grippers.launch.py >"$griplog" 2>&1 ) &
  GRIPPER_PID=$!
  echo "$GRIPPER_PID" > "$RUN_DIR/grippers_${TS}.pid"
  sleep 2
  kill -0 "$GRIPPER_PID" 2>/dev/null || frlr_die "gripper node did not start; see $griplog"
  frlr_ok "grippers started (pid $GRIPPER_PID); log: $griplog"
}

frlr_gripper_stop() {
  [[ -n "$GRIPPER_PID" ]] || return 0
  if kill -0 "$GRIPPER_PID" 2>/dev/null; then
    frlr_say "shut down gripper node (pid $GRIPPER_PID)"
    kill "$GRIPPER_PID" 2>/dev/null || true
    wait "$GRIPPER_PID" 2>/dev/null || true
    frlr_ok "grippers stopped"
  fi
  GRIPPER_PID=""
}

# ---------------------------------------------------------------------------
# RealSense wrist-camera connectivity guard -- `hold`=left/lbr_one/realsense_1,
# `move`=right/lbr_two/realsense_2 (topics per fixture_tracker.py CAMERA_TOPICS).
# ---------------------------------------------------------------------------
declare -A FRLR_CAM_TOPIC=(
  [hold]="/realsense_1/camera/color/image_rect"
  [move]="/realsense_2/camera/color/image_rect"
)

frlr_camera_ok() {   # frlr_camera_ok <hold|move> [timeout_s]
  local arm="$1" timeout="${2:-5}" topic="${FRLR_CAM_TOPIC[$1]}"
  python3 - "$topic" "$timeout" <<'PY'
import sys, time
import rclpy
from sensor_msgs.msg import Image
topic, timeout = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = rclpy.create_node("frlr_camera_guard")
box = {}
node.create_subscription(Image, topic, lambda m: box.setdefault("m", m), 10)
t0 = time.time()
while "m" not in box and time.time() - t0 < timeout:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if "m" in box else 1)
PY
}

frlr_export_nominal_if_missing() {
  if [[ -f "$FIX/nominal_world_pose.json" && "${FORCE_NOMINAL:-0}" != "1" ]]; then
    frlr_ok "nominal_world_pose.json present"
    return 0
  fi
  frlr_say "export fixture nominal pose (once per fixture generation)"
  ( cd "$FAB_DIR" && python -m planning.tools.export_fixture_nominal_pose --log-dir "$LOG_DIR_REL" )
  [[ -f "$FIX/nominal_world_pose.json" ]] || frlr_die "nominal_world_pose.json not produced"
  frlr_ok "wrote $FIX/nominal_world_pose.json"
}

frlr_cycle_jtc() {
  frlr_say "cycle the combined JTC  (state.desired := actual on both arms)"
  ros2 control set_controller_state joint_trajectory_controller inactive -c "/$ROBOT_NS/controller_manager" || true
  sleep 1
  ros2 control set_controller_state joint_trajectory_controller active   -c "/$ROBOT_NS/controller_manager"
  sleep 1
  frlr_ok "JTC cycled"
}

# ============================================================================
# 01 / 02  --  start-of-session lock-on for one arm
# ============================================================================
frlr_run_lockon() {
  local arm="$1" side="$2"
  local side_num; [[ "$arm" == "hold" ]] && side_num=1 || side_num=2
  local vpjson="$FIX/scan_program_${arm}.json"
  local lockjson="$FIX/scan_program_${arm}_lockon.json"
  local posejson="$FIX/${arm}_board_pose.json"

  frlr_say "[0/5] check RealSense wrist camera for ${side}/${arm}  (${FRLR_CAM_TOPIC[$arm]})"
  if frlr_camera_ok "$arm"; then
    frlr_ok "camera publishing -- proceeding with the ${arm} scan"
  else
    frlr_warn "no image on ${FRLR_CAM_TOPIC[$arm]} -- ${side}/${arm} camera not connected/publishing"
    # A pose from an earlier run must not be mistaken for the result of this
    # skipped scan by 03_corrected_plan.sh.  Preserve it for inspection, but
    # remove it from the active pose name so step 03 uses the other arm alone.
    if [[ -f "$posejson" ]]; then
      local posebackup="${posejson%.json}_backup_${TS}.json"
      mv -- "$posejson" "$posebackup"
      frlr_warn "archived stale ${arm} pose: $posejson -> $posebackup"
    fi
    frlr_warn "skipping the ${arm} scan sequence ($posejson will not be written)"
    return 0
  fi

  [[ -f "$MOTION" ]] || frlr_die "motion.pkl not found: $MOTION"
  frlr_export_nominal_if_missing

  frlr_say "[1/5] plan viewpoints from the live ${side}/${arm} pose  (NO MOTION)"
  local vplog="$RUN_DIR/vp_${arm}_${TS}.txt"
  ( cd "$SCAN_DIR" && python3 -m fixture_scan.run_viewpoint_planner --arm "$arm" \
      --nominal-pose "$FIX/nominal_world_pose.json" --motion-pkl "$MOTION" \
      --out "$vpjson" ) 2>&1 | tee "$vplog"
  [[ -f "$vpjson" ]] || frlr_die "viewpoint planner wrote no $vpjson"
  echo "--- key lines ---"
  grep -iE 'survivors \(scored\)|IK-feasible|selected \(diverse\)|segment tiers|sanity: viewpoint|planned TCP z|^wrote ' "$vplog" || true

  frlr_say "[2/5] truncate the program to $LOCKON_N_VIEWPOINTS viewpoint(s)  (NO MOTION)"
  python3 - "$FIX" "$arm" "$LOCKON_N_VIEWPOINTS" <<'PY'
import json, sys, numpy as np
FIX, arm, n_want = sys.argv[1], sys.argv[2], int(sys.argv[3])
p = json.load(open(f"{FIX}/scan_program_{arm}.json"))
n = min(n_want, len(p["viewpoints"]))
if n < n_want:
    print(f"  WARN: planner only produced {len(p['viewpoints'])} viewpoint(s), wanted {n_want}")
p["viewpoints"] = p["viewpoints"][:n]
p["meta"]["n_viewpoints"] = n
p["meta"]["segment_tiers"] = p["meta"].get("segment_tiers", [])[:n]
json.dump(p, open(f"{FIX}/scan_program_{arm}_lockon.json", "w"), indent=2)
print("  wrote", f"{FIX}/scan_program_{arm}_lockon.json", f"({n} viewpoint(s))")
print("  traj[0] (deg):", np.round(np.degrees(np.array(p["viewpoints"][0]["trajectory"][0])), 2).tolist())
PY

  frlr_say "[3/5] stale-lead-in guard: lock-on traj[0] vs the live ${arm} joints"
  set +e
  python3 - "$arm" "$lockjson" "$ROBOT_NS" "$SEAM_TOL_DEG" <<'PY'
import sys, json, math, time
arm, path, ns, tol = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
names = [f"lbr_{'one' if arm == 'hold' else 'two'}_A{i}" for i in range(1, 8)]
traj0 = json.load(open(path))["viewpoints"][0]["trajectory"][0]
import rclpy
from sensor_msgs.msg import JointState
rclpy.init()
node = rclpy.create_node("frlr_seam_check")
box = {}
node.create_subscription(JointState, f"/{ns}/joint_states", lambda m: box.setdefault("m", m), 10)
t0 = time.time()
while "m" not in box and time.time() - t0 < 8.0:
    rclpy.spin_once(node, timeout_sec=0.2)
rclpy.shutdown()
if "m" not in box:
    print(f"  no /{ns}/joint_states within 8 s -- guard SKIPPED"); sys.exit(2)
pos = dict(zip(box["m"].name, box["m"].position))
try:
    live = [pos[n] for n in names]
except KeyError as e:
    print(f"  joint {e} absent from joint_states -- guard SKIPPED"); sys.exit(2)
diffs = [abs(math.degrees(a - b)) for a, b in zip(traj0, live)]
w = max(range(7), key=diffs.__getitem__)
print("  traj[0] (deg):", ", ".join(f"{math.degrees(x):+.2f}" for x in traj0))
print("  live    (deg):", ", ".join(f"{math.degrees(x):+.2f}" for x in live))
print(f"  |delta| max = {diffs[w]:.2f} deg on {names[w]}  (tol {tol:.2f})")
sys.exit(0 if diffs[w] <= tol else 3)
PY
  local rc=$?
  set -e
  case "$rc" in
    0) frlr_ok "traj[0] within ${SEAM_TOL_DEG} deg of the live arm" ;;
    2) frlr_warn "could not verify (no joint_states)"; frlr_gate "proceed WITHOUT the stale-lead-in guard?" ;;
    *) frlr_die "traj[0] is > ${SEAM_TOL_DEG} deg from the live ${arm} arm -- stale lead-in.
       The viewpoint plan ([1/5]) was made from a pose the arm is no longer at, so the first
       goal's synthetic anchor->path[0] blend would step the JTC setpoint at goal-accept and
       trip the cabinet. Abort: JTC-cycle and re-run 0${side_num} so [1/5] re-plans the
       lead-in from the current pose. (Override only if you know why: SEAM_TOL_DEG=<bigger>.)" ;;
  esac

  frlr_cycle_jtc

  frlr_say "[4/5] drive the lock-on viewpoints  (MOTION, --jtc-time-scale $JTC_TIME_SCALE)"
  local scanlog="$RUN_DIR/scan_${arm}_${TS}.txt"
  ( cd "$SCAN_DIR" && python3 -m fixture_relocation_scan.scan_fixture --arm "$arm" \
      --scan-program "$lockjson" \
      --nominal-pose "$FIX/nominal_world_pose.json" --motion-pkl "$MOTION" \
      --out-dir "$FIX" --no-capture-depth --jtc-time-scale "$JTC_TIME_SCALE" ) 2>&1 | tee "$scanlog"
  [[ -f "$posejson" ]] || frlr_die "scan wrote no $posejson"

  frlr_say "[5/5] RESULT -- 0${side_num} ${side}/${arm} lock-on"
  python3 - "$posejson" "$FIX/nominal_world_pose.json" "$arm" <<'PY'
import json, sys, numpy as np
d = json.load(open(sys.argv[1]))
nominal = json.load(open(sys.argv[2]))
arm = sys.argv[3]
link0 = "lbr_one_link_0" if arm == "hold" else "lbr_two_link_0"
T = np.array(d["T_base_board"], float)
t = T[:3, 3]
nt = np.array(nominal["board_origin"][link0]["position_m"], float)
r = d.get("reproj_err_px")
print(f"  file          : {sys.argv[1]}")
print(f"  frame         : board origin expressed in the {arm} arm's {link0} (base) frame")
print("  measured t    : (%+.4f, %+.4f, %+.4f) m" % tuple(t))
print("  nominal  t    : (%+.4f, %+.4f, %+.4f) m   (y ~ -0.42/+0.42 is the inter-arm mount offset, not drift)" % tuple(nt))
print("  delta         : (%+.1f, %+.1f, %+.1f) mm  in %s" % (*(1000 * (t - nt)), link0))
print("  reproj_err_px :", r)
if isinstance(r, (int, float)):
    v = "PASS  (< 1.0 px)" if r < 1.0 else "REVIEW (1.0-1.5 px)" if r < 1.5 else "FAIL / REVIEW (>= 1.5 px)"
else:
    v = "FAIL / REVIEW (reproj_err_px missing)"
big = np.abs(1000 * (t - nt)) > 30
if big.any():
    v += "  |  WARN: delta > 30 mm on an axis -- check frame chain / fixture, not just this number"
print("  VERDICT       :", v)
PY
  frlr_ok "0${side_num} done.  next: run 0$(( side_num % 2 + 1 )), then 03_corrected_plan.sh"
  echo "artifacts: $FIX/{scan_program_${arm}.json, scan_program_${arm}_lockon.json, ${arm}_board_pose.json}"
}

# ============================================================================
# 03  --  combine board poses -> patch the plan -> play the corrected plan
# ============================================================================
frlr_run_corrected() {
  [[ -f "$FIX/nominal_world_pose.json" ]] || \
    frlr_die "missing $FIX/nominal_world_pose.json -- run 01_left_hold_lockon.sh first"

  local have_hold=0 have_move=0
  [[ -f "$FIX/hold_board_pose.json" ]] && have_hold=1
  [[ -f "$FIX/move_board_pose.json" ]] && have_move=1

  if [[ $have_hold -eq 0 && $have_move -eq 0 ]]; then
    frlr_die "no board pose captured for either arm (camera not connected/publishing for" \
             "hold and move) -- run 01_left_hold_lockon.sh and 02_right_move_lockon.sh first"
  elif [[ $have_hold -eq 1 && $have_move -eq 0 ]]; then
    frlr_warn "only hold/left board pose available -- move/right camera was not" \
              "connected/publishing during its scan; proceeding with a single-arm correction"
  elif [[ $have_hold -eq 0 && $have_move -eq 1 ]]; then
    frlr_warn "only move/right board pose available -- hold/left camera was not" \
              "connected/publishing during its scan; proceeding with a single-arm correction"
  else
    frlr_ok "both hold and move board poses available"
  fi

  frlr_say "[1/4] combine board pose(s) -> fixture_pose_correction.json  (NO MOTION)"
  set +e
  ( cd "$SCAN_DIR" && python3 - "$FIX" "$have_hold" "$have_move" <<'PY'
import json, sys, math, numpy as np
from scipy.spatial.transform import Rotation
from fixture_relocation_scan.scan_fixture import combine_into_correction
FIX = sys.argv[1]
have_hold, have_move = sys.argv[2] == "1", sys.argv[3] == "1"
nom_path = f"{FIX}/nominal_world_pose.json"
nominal = json.load(open(nom_path))
nwp = np.array(nominal["board_origin"]["world"]["position_m"], float)
q = nominal["board_origin"]["world"]["quaternion_wxyz"]
nyaw = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_euler("xyz")[2]

def res(a):
    d = json.load(open(f"{FIX}/{a}_board_pose.json"))
    return {"T_base_board": np.array(d["T_base_board"], float),
            "reproj_err_px": d.get("reproj_err_px"),
            "pose_path": f"{FIX}/{a}_board_pose.json",
            "cloud_path": f"{FIX}/{a}_pointcloud.ply"}

def report(r, a):
    T = r["T_base_board"]
    bfp = np.array(nominal["board_origin"]["lbr_one_link_0" if a == "hold" else "lbr_two_link_0"]["position_m"], float)
    wp = T[:3, 3] + (nwp - bfp)
    wy = Rotation.from_matrix(T[:3, :3]).as_euler("xyz")[2]
    print(f"    {a:4s}  reproj={r['reproj_err_px']}  "
          f"dx={(wp[0]-nwp[0])*1000:+.2f} mm  dy={(wp[1]-nwp[1])*1000:+.2f} mm  "
          f"dyaw={math.degrees(wy-nyaw):+.3f} deg")
    return wp, wy

print("  per-arm (world frame, vs nominal):")
if have_hold and have_move:
    hold, move = res("hold"), res("move")
    report(hold, "hold")
    report(move, "move")
    out = combine_into_correction(hold, move, nom_path, FIX)
elif have_hold:
    hold = res("hold")
    wp, wy = report(hold, "hold")
    print("  SINGLE-ARM correction: move/right camera unavailable -- using only the "
          "hold/left world-frame estimate (no averaging)")
    correction = {
        "dx_m": float(wp[0] - nwp[0]), "dy_m": float(wp[1] - nwp[1]),
        "dyaw_rad": float(wy - nyaw),
        "hold_pose_path": hold["pose_path"], "move_pose_path": None,
        "hold_cloud_path": hold["cloud_path"], "move_cloud_path": None,
    }
    out = f"{FIX}/fixture_pose_correction.json"
    with open(out, "w") as fp:
        json.dump(correction, fp, indent=2)
else:
    move = res("move")
    wp, wy = report(move, "move")
    print("  SINGLE-ARM correction: hold/left camera unavailable -- using only the "
          "move/right world-frame estimate (no averaging)")
    correction = {
        "dx_m": float(wp[0] - nwp[0]), "dy_m": float(wp[1] - nwp[1]),
        "dyaw_rad": float(wy - nyaw),
        "hold_pose_path": None, "move_pose_path": move["pose_path"],
        "hold_cloud_path": None, "move_cloud_path": move["cloud_path"],
    }
    out = f"{FIX}/fixture_pose_correction.json"
    with open(out, "w") as fp:
        json.dump(correction, fp, indent=2)

c = json.load(open(out))
print("  ->", out)
print(f"  COMBINED  dx={c['dx_m']*1000:+.2f} mm  dy={c['dy_m']*1000:+.2f} mm  "
      f"dyaw={math.degrees(c['dyaw_rad']):+.3f} deg")
pass  # bounds check disabled: accept any translation/rotation
PY
  )
  local rc=$?
  set -e
  [[ $rc -eq 0 ]] || frlr_die "combine step failed (rc=$rc)"

  if [[ "$ZERO_YAW" == "1" ]]; then
    frlr_say "ZERO_YAW=1 -> zero dyaw_rad, keep dx/dy, preserve dyaw_rad_computed"
    cp "$FIX/fixture_pose_correction.json" "$FIX/fixture_pose_correction_computed_${TS}.json"
    python3 - "$FIX/fixture_pose_correction.json" <<'PY'
import json, sys
p = sys.argv[1]; c = json.load(open(p))
c.setdefault("dyaw_rad_computed", c["dyaw_rad"]); c["dyaw_rad"] = 0.0
json.dump(c, open(p, "w"), indent=2)
print("  dyaw_rad -> 0.0   (dyaw_rad_computed =", c["dyaw_rad_computed"], ")")
PY
    frlr_ok "pre-zero backup: $FIX/fixture_pose_correction_computed_${TS}.json"
  fi

  if [[ $have_hold -eq 1 && $have_move -eq 1 ]]; then
    frlr_gate "per-arm dx/dy agree to a few mm and dyaw to < ~0.5 deg? (arms disagree > ~1 deg on dyaw with a slow camera -> re-run with ZERO_YAW=1). Proceed to PATCH?"
  else
    frlr_gate "SINGLE-ARM correction (no cross-arm agreement check possible) -- dx/dy/dyaw look plausible? Proceed to PATCH?"
  fi

  local review_file="$FIX/approved_pickup_candidates_${TS}.json"
  if [[ "$PREVIEW_MOVEIT" == "1" ]]; then
    frlr_say "[2/6] review ranked corrected pickup goals in MoveIt/RViz  (PLAN ONLY; NO MOTION; auto-accept top candidate)"
    local -a review_args=(
      --log-dir "$LOG_DIR_REL"
      --assembly-dir "$ASSEMBLY_DIR"
      --correction "$FIX/fixture_pose_correction.json"
      --out "$review_file"
    )
    [[ "$INTERACTIVE_MOVEIT" == "1" ]] && review_args+=(--interactive)
    ( cd "$FAB_DIR" && python -m planning.tools.review_fixture_pickup_ik "${review_args[@]}" )
    [[ -f "$review_file" ]] || frlr_die "IK review did not write $review_file"
  else
    frlr_warn "MoveIt IK review disabled with --no-preview-moveit; patcher will use legacy local selection"
  fi

  frlr_say "[3/6] patch the hover, descent, grasp, and lift paths  (NO MOTION)"
  SCRATCH="${SCRATCH:-/tmp/${PLAN}_corrected_${TS}}"
  [[ -e "$SCRATCH" ]] && frlr_die "SCRATCH already exists: $SCRATCH (the patcher needs a fresh dir)"
  local patchlog="$RUN_DIR/patch_${TS}.txt"
  local -a patch_args=(
    --log-dir "$LOG_DIR_REL"
    --assembly-dir "$ASSEMBLY_DIR"
    --correction "$FIX/fixture_pose_correction.json"
    --out-dir "$SCRATCH"
  )
  [[ "$PREVIEW_MOVEIT" == "1" ]] && patch_args+=(--approved-candidates "$review_file")
  ( cd "$FAB_DIR" && python -m planning.patch_motion_for_fixture_correction "${patch_args[@]}" ) \
    2>&1 | tee "$patchlog"
  [[ -f "$SCRATCH/motion.pkl" && -f "$SCRATCH/correction_report.json" ]] || \
    frlr_die "patch did not write both $SCRATCH/motion.pkl and $SCRATCH/correction_report.json"
  echo "--- corrected paths ---"
  grep -iE '^\[patch\]|least-motion IK|drift|from nominal|byte-identical|entries chang|joint-limit|hover|descent|grasp|lift' "$patchlog" || true

  frlr_say "[4/6] verify correction report and all five pickups  (NO MOTION)"
  python3 - "$SCRATCH" <<'PY'
import hashlib
import json
import pathlib
import sys

scratch = pathlib.Path(sys.argv[1])
motion = scratch / "motion.pkl"
report_path = scratch / "correction_report.json"
report = json.loads(report_path.read_text(encoding="utf-8"))
if report.get("status") != "validated":
    raise SystemExit(f"correction report status is {report.get('status')!r}")
actual = hashlib.sha256(motion.read_bytes()).hexdigest()
if report.get("corrected_motion_sha256") != actual:
    raise SystemExit("corrected motion hash does not match correction report")
pickups = report.get("pickups", [])
if len(pickups) != 5:
    raise SystemExit(f"expected five pickup validations, found {len(pickups)}")
if any(p.get("validation") != "passed" for p in pickups):
    raise SystemExit("one or more pickup validations are missing or failed")
print(f"validated correction report: {motion} (5 pickups, hash OK)")
for pickup in pickups:
    print("  {} part {}: hover={}, grasp={}, lift-hover={}".format(
        pickup["actor"], pickup["part_id"],
        pickup["corrected_hover_waypoint_index"],
        pickup["corrected_grasp_waypoint_index"],
        pickup["corrected_lift_hover_waypoint_index"],
    ))
PY

  frlr_say "[5/6] offline FK validation of hover, descent, grasp, and lift paths  (NO MOTION)"
  ( cd "$FAB_DIR" && python -m planning.tools.validate_corrected_fixture_plan \
      --source-log-dir "$LOG_DIR_REL" \
      --corrected-dir "$SCRATCH" ) | tee "$RUN_DIR/validate_${TS}.txt"

  frlr_gate "report/hash/all five pickups and offline FK validation passed; terminals A-C up$( [[ "$WITH_GRIPPER" == "1" ]] && echo ' + D' ), e-stop ready. PLAY the corrected plan on HARDWARE?"

  frlr_say "[6/6] play the corrected plan via the ROS validation wrapper  (MOTION, --time-scale $EXEC_TIME_SCALE$( [[ "$WITH_GRIPPER" == "1" ]] && echo '  --gripper' ))"
  frlr_source_ros_only
  local playlog="$RUN_DIR/play_${TS}.txt"
  local exec_scratch="${EXEC_SCRATCH:-${SCRATCH}_execution}"
  [[ -e "$exec_scratch" ]] && frlr_die "EXEC_SCRATCH already exists: $exec_scratch (the ROS wrapper needs a fresh dir)"
  local gripflag=(); [[ "$WITH_GRIPPER" == "1" ]] && gripflag=(--gripper)
  local yieldflag=(); [[ "$YIELD_EXECUTOR" == "1" ]] && yieldflag=(--yield)
  local approved_candidates=""
  if [[ "$PREVIEW_MOVEIT" == "1" && -f "$review_file" ]]; then
    approved_candidates="$review_file"
    frlr_ok "reusing reviewed IK candidates for the play step: $approved_candidates"
  fi
  set +e
  FABRICA_PDZ_DIR="$FAB_DIR" CONDA_ENV="$CONDA_ENV" ASSEMBLY_DIR="$ASSEMBLY_DIR" \
    EXECUTOR=fri_cartesian_impedance_plan_executor_node ROBOT_NS="$ROBOT_NS" \
    APPROVED_CANDIDATES="$approved_candidates" \
    PREPATCHED_PLAN_DIR="$SCRATCH" \
    "$ROS_RUN_CORRECTED_PLAN" "$LOG_DIR_REL" "$exec_scratch" \
    --time-scale "$EXEC_TIME_SCALE" ${gripflag[@]+"${gripflag[@]}"} \
    ${yieldflag[@]+"${yieldflag[@]}"} 2>&1 | tee "$playlog"
  local play_rc=${PIPESTATUS[0]}
  set -e

  frlr_say "RESULT -- 03 corrected plan"
  echo "  correction  : $FIX/fixture_pose_correction.json"
  echo "  reviewed plan: $SCRATCH/motion.pkl"
  echo "  executed plan: $exec_scratch/motion.pkl"
  echo "  executor rc : $play_rc"
  echo "--- executor key lines ---"
  grep -nE "log_dir =|state=|holding|no seam step|seam step |GOAL_TOLERANCE|PATH_TOLERANCE|RCLError|clip|abort|SUCCEED|FAIL" "$playlog" | tail -40 || true
  if [[ $play_rc -eq 0 ]]; then
    frlr_ok "executor exited 0 -- the full corrected plan ran"
  else
    frlr_warn "executor exited $play_rc -- inspect $playlog"
  fi
}
