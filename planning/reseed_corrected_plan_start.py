"""Re-seed the corrected plan's first arm move so it starts where the arms actually are.

The corrected motion.pkl's first two arm entries (``move``/``arm`` and ``hold``/``arm``,
usually the single-waypoint ``init`` "ready" pose) are the plan's *nominal* start config,
not the measured pose the arms are parked at after the fixture scan / lock-on. The plan
executor bridges that gap with one synthetic ``measured -> path[0]`` segment; when the gap
is ~20-27 deg on A2 (the common case here) that segment is a fast shoulder move out of a
dead stop and starves the FRI cabinet's Cartesian-impedance tracking margin -> lurch /
Level-1 stop. Every later goal seam is continuous, so only this first move is affected.

This tool reads one ``/<robot-ns>/joint_states``, then for the FIRST arm entry of each role
replaces waypoint 0 with the measured config and prepends a linearly interpolated ramp up
to the original waypoint 0 (~``--ramp-seconds`` of travel at the executor's 30 Hz). The
executor's own velocity/acceleration bounding then re-profiles the ramp; no single segment
is a large jump.

Runs AFTER run_corrected_plan.sh's hash gate and JTC cycle, as the last mutation before the
executor starts, so the measured pose is as fresh as possible. Best-effort: on any failure
it exits non-zero and the caller falls back to the executor's own bridge. Writes
``motion.pkl.prereseed_bak`` and ``start_reseed.json`` next to the plan.

    conda run -n fabrica-kuka-pdz8 python -m planning.reseed_corrected_plan_start \
        --scratch-dir /tmp/..._execution --robot-ns lbr_dual_arm
"""

import argparse
import json
import os
import pickle
import shutil
import sys
import time
from datetime import datetime, timezone

import numpy as np

FPS = 30.0                       # must match plan_executor_node.py
RAMP_SECONDS_DEFAULT = 2.5
# Per-waypoint ceiling inside the ramp. For any gap large enough that this (not
# RAMP_SECONDS_DEFAULT) sets the point count -- i.e. ceil(gap/STEP_MAX_RAD) > round(2.5*FPS)=75,
# true past ~37.5 deg of gap -- the ramp's steady-state cruise speed is STEP_MAX_RAD*FPS,
# independent of gap size. At 0.5 deg this was ~15 deg/s, confirmed too fast for a "homing" move
# on plumbers_block_new_3 (2026-09-14 21:27 run: 138.6 deg gap -> 279-pt/9.3s ramp, 39.5 deg gap
# -> 81-pt/2.7s ramp, both ~15 deg/s cruise -- the executor's own accel limiter was already
# catching and stretching only the few boundary segments correctly, this was the steady cruise
# speed itself). Halved to ~7.5 deg/s cruise.
STEP_MAX_RAD = np.radians(0.25)  # per-waypoint ceiling inside the ramp
SKIP_BELOW_RAD = np.radians(2.0)  # gap this small: leave it, the executor blend floor copes

ROLE_TO_ARM = {"hold": "lbr_one", "move": "lbr_two"}
ARM_JOINTS = {
    "lbr_one": [f"lbr_one_A{i}" for i in range(1, 8)],
    "lbr_two": [f"lbr_two_A{i}" for i in range(1, 8)],
}


def _read_joint_states(robot_ns, timeout_s):
    """One /<robot_ns>/joint_states message as a {name: position} dict (rclpy)."""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = Node("reseed_corrected_plan_start")
    holder = {}

    def _cb(msg):
        holder.update(dict(zip(msg.name, msg.position)))

    node.create_subscription(JointState, f"/{robot_ns}/joint_states", _cb, 10)
    deadline = time.monotonic() + float(timeout_s)
    try:
        while rclpy.ok() and not holder and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not holder:
        raise RuntimeError(
            f"no /{robot_ns}/joint_states within {timeout_s:g}s")
    return holder


def _first_arm_entry_per_role(motion):
    """{role: index} of the first ('<role>', 'arm', ...) entry, roles in ROLE_TO_ARM."""
    out = {}
    for i, entry in enumerate(motion):
        role, body_type = entry[0], entry[1]
        if body_type == "arm" and role in ROLE_TO_ARM and role not in out:
            out[role] = i
        if len(out) == len(ROLE_TO_ARM):
            break
    return out


def _build_ramp(q_meas, orig, ramp_seconds):
    """linspace(q_meas -> orig[0]) with enough points for ramp_seconds at FPS and
    <= STEP_MAX_RAD per step, then the untouched tail orig[1:]. Returns (new_value, n_pts)."""
    orig = np.asarray(orig, dtype=float)
    gap = np.abs(orig[0] - q_meas)
    n_seg = max(int(round(ramp_seconds * FPS)),
                int(np.ceil(gap.max() / STEP_MAX_RAD)))
    ramp = np.linspace(q_meas, orig[0], n_seg + 1)      # (n_seg+1, 7), ends exactly at orig[0]
    return np.vstack([ramp, orig[1:]]), int(n_seg + 1)


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scratch-dir", required=True,
                    help="execution plan dir containing motion.pkl")
    ap.add_argument("--robot-ns", default="lbr_dual_arm",
                    help="joint_states namespace (default: %(default)s)")
    ap.add_argument("--ramp-seconds", type=float, default=RAMP_SECONDS_DEFAULT,
                    help="approx ramp duration at 30 Hz (default: %(default)s)")
    ap.add_argument("--joint-states-timeout", type=float, default=5.0)
    ap.add_argument("--dry-run", action="store_true",
                    help="report the gap and planned ramp, write nothing")
    args = ap.parse_args(argv)

    motion_path = os.path.join(args.scratch_dir, "motion.pkl")
    if not os.path.isfile(motion_path):
        print(f"reseed: {motion_path} not found", file=sys.stderr)
        return 2

    with open(motion_path, "rb") as fp:
        motion = pickle.load(fp)
    motion = [list(entry) for entry in motion]

    targets = _first_arm_entry_per_role(motion)
    if not targets:
        print("reseed: no arm entries in motion.pkl -- nothing to do", file=sys.stderr)
        return 2

    try:
        names_to_pos = _read_joint_states(args.robot_ns, args.joint_states_timeout)
    except Exception as exc:  # noqa: BLE001 -- best-effort; caller falls back
        print(f"reseed: {exc}", file=sys.stderr)
        return 1

    changes = []
    for role, idx in sorted(targets.items()):
        arm = ROLE_TO_ARM[role]
        try:
            q_meas = np.array([names_to_pos[j] for j in ARM_JOINTS[arm]], dtype=float)
        except KeyError as exc:
            print(f"reseed: joint {exc} missing from /{args.robot_ns}/joint_states",
                  file=sys.stderr)
            return 1
        orig = np.asarray(motion[idx][2], dtype=float)
        if orig.ndim != 2 or orig.shape[1] != 7:
            print(f"reseed: {role}/arm[{idx}] value shape {orig.shape} unexpected -- skip",
                  file=sys.stderr)
            continue
        gap = np.abs(orig[0] - q_meas)
        worst_j = int(np.argmax(gap))
        if gap.max() <= SKIP_BELOW_RAD:
            print(f"reseed: {role}/{arm} already within "
                  f"{np.degrees(gap.max()):.2f} deg of wp0 -- left as is")
            continue
        new_value, n_pts = _build_ramp(q_meas, orig, args.ramp_seconds)
        changes.append({
            "role": role, "arm": arm, "motion_index": idx,
            "gap_deg": [round(float(x), 3) for x in np.degrees(gap)],
            "worst_joint": ARM_JOINTS[arm][worst_j],
            "worst_gap_deg": round(float(np.degrees(gap[worst_j])), 2),
            "orig_waypoints": int(orig.shape[0]),
            "ramp_points": n_pts,
            "new_waypoints": int(new_value.shape[0]),
            "added_seconds_approx": round((n_pts - 1) / FPS, 2),
            "measured_q_deg": [round(float(x), 3) for x in np.degrees(q_meas)],
            "orig_wp0_deg": [round(float(x), 3) for x in np.degrees(orig[0])],
        })
        motion[idx][2] = new_value
        print(f"reseed: {role}/{arm} wp0 {np.degrees(gap[worst_j]):+.1f} deg on "
              f"{ARM_JOINTS[arm][worst_j]} -> {n_pts}-point ramp "
              f"(~{(n_pts - 1) / FPS:.1f}s), then {orig.shape[0] - 1} original waypoints")

    if not changes:
        print("reseed: nothing exceeded the skip threshold -- motion.pkl untouched")
        return 0
    if args.dry_run:
        print("reseed: --dry-run, motion.pkl untouched")
        return 0

    backup = motion_path + ".prereseed_bak"
    if not os.path.exists(backup):
        shutil.copy2(motion_path, backup)
    tmp = motion_path + ".tmp"
    with open(tmp, "wb") as fp:
        pickle.dump([tuple(entry) for entry in motion], fp)
    os.replace(tmp, motion_path)

    receipt = {
        "tool": "planning.reseed_corrected_plan_start",
        "utc": datetime.now(timezone.utc).isoformat(),
        "robot_ns": args.robot_ns,
        "ramp_seconds": args.ramp_seconds,
        "motion_pkl": motion_path,
        "backup": backup,
        "changes": changes,
    }
    with open(os.path.join(args.scratch_dir, "start_reseed.json"), "w") as fp:
        json.dump(receipt, fp, indent=2)
    print(f"reseed: wrote {motion_path} ({len(changes)} arm entr"
          f"{'y' if len(changes) == 1 else 'ies'} re-seeded); backup {backup}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
