"""Locate pickup approach/descent/lift boundaries in a legacy ``motion.pkl``.

This is an offline diagnostic and migration tool.  It never modifies ``motion.pkl``.
It discovers pickups from the arm/gripper ordering, evaluates the tool poses with FK,
and writes a hash-bound JSON manifest for later online correction.

A legacy path is only labelled as containing a pre-grasp hover when its final
contiguous motion is sufficiently straight, pose preserving, and at least
``--minimum-clearance-cm`` long.  Missing boundaries are reported explicitly; the
later correction stage must synthesize and plan those hovers.

Run from the Fabrica-pdz root in the fabrica-kuka-pdz8 environment::

    python -m planning.tools.detect_legacy_pickup_boundaries \\
      --log-dir logs/kuka_pdz8_cm_aruco/plumbers_block_new_3 \\
      --output planning/legacy_fixture_boundaries/plumbers_block_new_3.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pickle
from dataclasses import dataclass
from math import acos, degrees
from pathlib import Path
from typing import Any, Iterable

import numpy as np


SCHEMA_VERSION = 1
DEFAULT_MINIMUM_CLEARANCE_CM = 3.0
DEFAULT_LATERAL_TOLERANCE_CM = 0.03
DEFAULT_ORIENTATION_TOLERANCE_DEG = 0.10
DEFAULT_MONOTONIC_TOLERANCE_CM = 0.02
SYNTHETIC_HOVER_CLEARANCE_CM = 5.0


@dataclass(frozen=True)
class LineResult:
    boundary_index: int
    clearance_cm: float
    lateral_error_cm: float
    orientation_error_deg: float


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def validate_manifest_hash(manifest: dict[str, Any], motion_path: Path) -> None:
    expected = manifest.get("motion_sha256")
    actual = _sha256(motion_path)
    if expected != actual:
        raise RuntimeError(
            f"legacy boundary manifest hash mismatch for {motion_path}: "
            f"expected {expected}, got {actual}; regenerate and review the manifest"
        )


def _rotation_error_deg(reference: np.ndarray, value: np.ndarray) -> float:
    cosine = np.clip((np.trace(reference.T @ value) - 1.0) / 2.0, -1.0, 1.0)
    return degrees(acos(float(cosine)))


def _poses(chain: Any, path: Iterable[Iterable[float]]) -> np.ndarray:
    return np.asarray([
        chain.forward_kinematics(chain.active_to_full(np.asarray(q, dtype=float)))
        for q in path
    ])


def _retract_axis(grasp_pose: np.ndarray, arm_type: str) -> np.ndarray:
    tool_axis = 0 if arm_type == "ur5e" else 2
    axis = -np.asarray(grasp_pose[:3, tool_axis], dtype=float)
    return axis / np.linalg.norm(axis)


def _scan_line_from_grasp(
    poses: np.ndarray,
    arm_type: str,
    *,
    reverse: bool,
    lateral_tolerance_cm: float,
    orientation_tolerance_deg: float,
    monotonic_tolerance_cm: float,
) -> LineResult:
    """Scan a contiguous Cartesian line away from the grasp endpoint.

    ``reverse=True`` handles an incoming approach whose grasp is its last point.
    Otherwise the grasp is the first point and the scan handles the outgoing lift.
    """
    grasp_i = len(poses) - 1 if reverse else 0
    grasp = poses[grasp_i]
    axis = _retract_axis(grasp, arm_type)
    indices = range(grasp_i, -1, -1) if reverse else range(grasp_i, len(poses))
    accepted = grasp_i
    previous_along = 0.0
    final_lateral = 0.0
    final_rotation = 0.0
    for index in indices:
        delta = poses[index, :3, 3] - grasp[:3, 3]
        along = float(delta @ axis)
        lateral = float(np.linalg.norm(delta - along * axis))
        rotation = _rotation_error_deg(grasp[:3, :3], poses[index, :3, :3])
        if along < -monotonic_tolerance_cm:
            break
        if lateral > lateral_tolerance_cm or rotation > orientation_tolerance_deg:
            break
        if along + monotonic_tolerance_cm < previous_along:
            break
        accepted = index
        previous_along = along
        final_lateral = lateral
        final_rotation = rotation
    return LineResult(accepted, previous_along, final_lateral, final_rotation)


def _next_matching_arm(paths: list[Any], start: int, actor: str) -> int | None:
    for index in range(start, len(paths)):
        if paths[index][0] == actor and paths[index][1] == "arm":
            return index
    return None


def _previous_matching_arm(paths: list[Any], start: int, actor: str) -> int | None:
    for index in range(start, -1, -1):
        if paths[index][0] == actor and paths[index][1] == "arm":
            return index
    return None


def _discover_pickups(paths: list[Any]) -> list[dict[str, Any]]:
    pickups = []
    for close_index, (actor, body, _, _, task) in enumerate(paths):
        if body != "gripper" or task != "close":
            continue
        approach_index = _previous_matching_arm(paths, close_index - 1, actor)
        lift_index = _next_matching_arm(paths, close_index + 1, actor)
        if approach_index is None or lift_index is None:
            continue
        approach = paths[approach_index]
        lift = paths[lift_index]
        # Fixture pickups approach without a part and leave while carrying it.
        if approach[3] is not None or lift[3] is None:
            continue
        pickups.append({
            "actor": actor,
            "part_id": str(lift[3]),
            "approach_motion_index": approach_index,
            "grasp_waypoint_index": len(approach[2]) - 1,
            "close_motion_index": close_index,
            "lift_motion_index": lift_index,
            "lift_start_waypoint_index": 0,
        })
    return pickups


def analyze(
    log_dir: Path,
    *,
    minimum_clearance_cm: float = DEFAULT_MINIMUM_CLEARANCE_CM,
    lateral_tolerance_cm: float = DEFAULT_LATERAL_TOLERANCE_CM,
    orientation_tolerance_deg: float = DEFAULT_ORIENTATION_TOLERANCE_DEG,
) -> dict[str, Any]:
    from planning.robot.util_arm import get_arm_chain

    motion_path = log_dir / "motion.pkl"
    with motion_path.open("rb") as stream:
        paths = pickle.load(stream)
    with (log_dir / "grasps.pkl").open("rb") as stream:
        arm_type = pickle.load(stream)["arm"]
    chains = {actor: get_arm_chain(arm_type, actor) for actor in ("move", "hold")}
    pickups = _discover_pickups(paths)

    for pickup in pickups:
        actor = pickup["actor"]
        chain = chains[actor]
        approach_poses = _poses(chain, paths[pickup["approach_motion_index"]][2])
        lift_poses = _poses(chain, paths[pickup["lift_motion_index"]][2])
        descent = _scan_line_from_grasp(
            approach_poses, arm_type, reverse=True,
            lateral_tolerance_cm=lateral_tolerance_cm,
            orientation_tolerance_deg=orientation_tolerance_deg,
            monotonic_tolerance_cm=DEFAULT_MONOTONIC_TOLERANCE_CM,
        )
        grasp_pose = approach_poses[-1]
        retract_axis = _retract_axis(grasp_pose, arm_type)
        lift = _scan_line_from_grasp(
            lift_poses, arm_type, reverse=False,
            lateral_tolerance_cm=lateral_tolerance_cm,
            orientation_tolerance_deg=orientation_tolerance_deg,
            monotonic_tolerance_cm=DEFAULT_MONOTONIC_TOLERANCE_CM,
        )
        has_hover = descent.clearance_cm >= minimum_clearance_cm
        pickup["grasp_position_cm"] = grasp_pose[:3, 3].tolist()
        pickup["retract_axis_world"] = retract_axis.tolist()
        pickup["retract_axis_tilt_from_world_z_deg"] = degrees(acos(float(np.clip(
            retract_axis @ np.array([0.0, 0.0, 1.0]), -1.0, 1.0))))
        pickup["descent_detected"] = has_hover
        pickup["hover_waypoint_index"] = descent.boundary_index if has_hover else None
        pickup["hover_position_cm"] = (
            approach_poses[descent.boundary_index, :3, 3].tolist() if has_hover else None
        )
        pickup["descent_clearance_cm"] = descent.clearance_cm
        pickup["descent_lateral_error_cm"] = descent.lateral_error_cm
        pickup["descent_orientation_error_deg"] = descent.orientation_error_deg
        pickup["lift_hover_waypoint_index"] = lift.boundary_index
        pickup["lift_hover_position_cm"] = lift_poses[lift.boundary_index, :3, 3].tolist()
        pickup["lift_clearance_cm"] = lift.clearance_cm
        pickup["lift_lateral_error_cm"] = lift.lateral_error_cm
        pickup["lift_orientation_error_deg"] = lift.orientation_error_deg
        if not has_hover:
            grasp = approach_poses[-1]
            synthetic = grasp.copy()
            synthetic[:3, 3] += _retract_axis(grasp, arm_type) * SYNTHETIC_HOVER_CLEARANCE_CM
            pickup["required_action"] = "synthesize_hover_and_replan_approach"
            pickup["suggested_hover_pose_cm"] = synthetic.tolist()

    return {
        "schema_version": SCHEMA_VERSION,
        "kind": "legacy_pickup_boundaries",
        "plan_name": log_dir.name,
        "motion_sha256": _sha256(motion_path),
        "arm_type": arm_type,
        "detection": {
            "minimum_clearance_cm": minimum_clearance_cm,
            "lateral_tolerance_cm": lateral_tolerance_cm,
            "orientation_tolerance_deg": orientation_tolerance_deg,
            "monotonic_tolerance_cm": DEFAULT_MONOTONIC_TOLERANCE_CM,
            "synthetic_hover_clearance_cm": SYNTHETIC_HOVER_CLEARANCE_CM,
        },
        "pickups": pickups,
    }


def _print_report(manifest: dict[str, Any]) -> None:
    print(f"plan: {manifest['plan_name']}")
    print(f"motion sha256: {manifest['motion_sha256']}")
    print(f"pickups: {len(manifest['pickups'])}")
    for pickup in manifest["pickups"]:
        hover = pickup["hover_waypoint_index"]
        hover_position = pickup["hover_position_cm"]
        state = (f"hover={hover} xyz={np.round(hover_position, 3).tolist()}"
                 if hover is not None else "NO DISTINCT DESCENT")
        print(
            f"  part {pickup['part_id']} {pickup['actor']}: "
            f"approach motion[{pickup['approach_motion_index']}] {state}, "
            f"grasp xyz={np.round(pickup['grasp_position_cm'], 3).tolist()}, "
            f"descent={pickup['descent_clearance_cm']:.3f} cm; "
            f"axis tilt={pickup['retract_axis_tilt_from_world_z_deg']:.3f} deg; "
            f"close motion[{pickup['close_motion_index']}]; "
            f"lift motion[{pickup['lift_motion_index']}] "
            f"hover={pickup['lift_hover_waypoint_index']} "
            f"xyz={np.round(pickup['lift_hover_position_cm'], 3).tolist()} "
            f"lift={pickup['lift_clearance_cm']:.3f} cm"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--check-manifest", type=Path)
    parser.add_argument("--minimum-clearance-cm", type=float, default=DEFAULT_MINIMUM_CLEARANCE_CM)
    parser.add_argument("--lateral-tolerance-cm", type=float, default=DEFAULT_LATERAL_TOLERANCE_CM)
    parser.add_argument("--orientation-tolerance-deg", type=float, default=DEFAULT_ORIENTATION_TOLERANCE_DEG)
    args = parser.parse_args()
    motion_path = args.log_dir / "motion.pkl"
    if args.check_manifest:
        with args.check_manifest.open("r", encoding="utf-8") as stream:
            manifest = json.load(stream)
        validate_manifest_hash(manifest, motion_path)
        print(f"manifest hash matches {motion_path}")
        return
    manifest = analyze(
        args.log_dir,
        minimum_clearance_cm=args.minimum_clearance_cm,
        lateral_tolerance_cm=args.lateral_tolerance_cm,
        orientation_tolerance_deg=args.orientation_tolerance_deg,
    )
    _print_report(manifest)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", encoding="utf-8") as stream:
            json.dump(manifest, stream, indent=2)
            stream.write("\n")
        print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
