"""Offline FK validation for a patched fixture-correction motion plan."""

from __future__ import annotations

import argparse
import json
import pickle
from pathlib import Path

import numpy as np

from planning.robot.util_arm import get_arm_chain
from planning.utils.motion_semantics import motion_sha256


POSITION_TOLERANCE_CM = 2e-3
ROTATION_METRIC_TOLERANCE = 1e-4
CONTINUITY_TOLERANCE_RAD = 1e-9


def _poses(chain, path):
    return np.asarray([
        chain.forward_kinematics(chain.active_to_full(np.asarray(q, dtype=float)))
        for q in path
    ])


def validate(corrected_dir: Path, source_log_dir: Path) -> dict:
    motion_path = corrected_dir / "motion.pkl"
    report_path = corrected_dir / "correction_report.json"
    with motion_path.open("rb") as stream:
        motion = pickle.load(stream)
    with report_path.open("r", encoding="utf-8") as stream:
        report = json.load(stream)
    if report.get("status") != "validated":
        raise RuntimeError("correction report is not validated")
    if report.get("corrected_motion_sha256") != motion_sha256(motion_path):
        raise RuntimeError("corrected motion hash does not match report")
    with (source_log_dir / "grasps.pkl").open("rb") as stream:
        arm_type = pickle.load(stream)["arm"]
    chains = {actor: get_arm_chain(arm_type, actor) for actor in ("move", "hold")}

    results = []
    n_pickups = len(report["pickups"])
    for pickup_i, pickup in enumerate(report["pickups"], start=1):
        print(f"[validate] pickup {pickup_i}/{n_pickups}: {pickup['actor']} part {pickup['part_id']} "
              "-- checking hover/descent/grasp/lift FK")
        chain = chains[pickup["actor"]]
        approach = np.asarray(motion[pickup["approach_motion_index"]][2], dtype=float)
        lift = np.asarray(motion[pickup["lift_motion_index"]][2], dtype=float)
        if pickup.get("used_untransformed_nominal_tail"):
            reconnect = pickup.get("fixture_exit_reconnect")
            if reconnect not in {"direct_joint", "cartesian_bridge"}:
                raise RuntimeError(
                    f"part {pickup['part_id']} has a reused nominal lift tail without a "
                    f"validated fixture-exit reconnect mode")
        hi = int(pickup["corrected_hover_waypoint_index"])
        gi = int(pickup["corrected_grasp_waypoint_index"])
        lhi = int(pickup["corrected_lift_hover_waypoint_index"])
        descent_q, lift_q = approach[hi:gi + 1], lift[:lhi + 1]
        if np.max(np.abs(descent_q[0] - lift_q[-1])) > CONTINUITY_TOLERANCE_RAD:
            raise RuntimeError(f"part {pickup['part_id']} hover joint continuity failed")
        if np.max(np.abs(descent_q[-1] - lift_q[0])) > CONTINUITY_TOLERANCE_RAD:
            raise RuntimeError(f"part {pickup['part_id']} grasp joint continuity failed")
        descent, lifting = _poses(chain, descent_q), _poses(chain, lift_q)
        height = float(descent[0, 2, 3] - descent[-1, 2, 3])
        descent_xy = float(np.max(np.linalg.norm(
            descent[:, :2, 3] - descent[-1, :2, 3], axis=1)))
        lift_xy = float(np.max(np.linalg.norm(
            lifting[:, :2, 3] - lifting[0, :2, 3], axis=1)))
        descent_rot = float(max(
            1.0 - np.trace(p[:3, :3].T @ descent[-1, :3, :3]) / 3.0
            for p in descent))
        lift_rot = float(max(
            1.0 - np.trace(p[:3, :3].T @ lifting[0, :3, :3]) / 3.0
            for p in lifting))
        if abs(height - 5.0) > POSITION_TOLERANCE_CM:
            raise RuntimeError(f"part {pickup['part_id']} hover height is {height:.6f} cm")
        if np.any(np.diff(descent[:, 2, 3]) > POSITION_TOLERANCE_CM):
            raise RuntimeError(f"part {pickup['part_id']} descent is not monotonic")
        if np.any(np.diff(lifting[:, 2, 3]) < -POSITION_TOLERANCE_CM):
            raise RuntimeError(f"part {pickup['part_id']} lift is not monotonic")
        if max(descent_xy, lift_xy) > POSITION_TOLERANCE_CM:
            raise RuntimeError(f"part {pickup['part_id']} vertical path changes XY")
        if max(descent_rot, lift_rot) > ROTATION_METRIC_TOLERANCE:
            raise RuntimeError(f"part {pickup['part_id']} vertical path changes orientation")
        results.append({
            "part_id": pickup["part_id"], "actor": pickup["actor"],
            "hover_height_cm": height, "descent_xy_error_cm": descent_xy,
            "lift_xy_error_cm": lift_xy, "descent_rotation_metric": descent_rot,
            "lift_rotation_metric": lift_rot,
        })
        print(f"[validate] pickup {pickup_i}/{n_pickups}: {pickup['actor']} part {pickup['part_id']} OK "
              f"(hover={height:.3f}cm descent_xy={descent_xy:.2e}cm lift_xy={lift_xy:.2e}cm; "
              f"reconnect={pickup.get('fixture_exit_reconnect')})")
    return {"status": "passed", "pickups": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--corrected-dir", type=Path, required=True)
    parser.add_argument("--source-log-dir", type=Path, required=True)
    args = parser.parse_args()
    result = validate(args.corrected_dir, args.source_log_dir)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
