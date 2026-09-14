"""Versioned sidecar metadata for semantic boundaries in ``motion.pkl``."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any


SCHEMA_VERSION = 1


def motion_sha256(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def discover_pickups(paths: list[Any]) -> list[dict[str, Any]]:
    """Find fixture pickups: approach empty-handed, close, then leave with a part."""
    pickups = []
    for close_i, (actor, body, _, _, task) in enumerate(paths):
        if body != "gripper" or task != "close":
            continue
        approach_i = next((i for i in range(close_i - 1, -1, -1)
                           if paths[i][0] == actor and paths[i][1] == "arm"), None)
        lift_i = next((i for i in range(close_i + 1, len(paths))
                       if paths[i][0] == actor and paths[i][1] == "arm"), None)
        if approach_i is None or lift_i is None:
            continue
        approach, lift = paths[approach_i], paths[lift_i]
        if approach[3] is not None or lift[3] is None:
            continue
        pickups.append({
            "actor": actor,
            "part_id": str(lift[3]),
            "approach_motion_index": approach_i,
            "grasp_waypoint_index": len(approach[2]) - 1,
            "close_motion_index": close_i,
            "lift_motion_index": lift_i,
            "lift_start_waypoint_index": 0,
        })
    return pickups


def build_motion_semantics(paths: list[Any], motion_path: str | Path,
                           path_sections: dict[int, dict[str, int]]) -> dict[str, Any]:
    pickups = discover_pickups(paths)
    for pickup in pickups:
        approach_sections = path_sections.get(pickup["approach_motion_index"])
        lift_sections = path_sections.get(pickup["lift_motion_index"])
        if approach_sections is None or lift_sections is None:
            raise RuntimeError(f"missing path-section metadata for pickup part {pickup['part_id']}")
        goal_count = approach_sections["goal_retract_count"]
        pickup["hover_waypoint_index"] = (
            approach_sections["start_retract_count"] + approach_sections["core_count"]
            if goal_count else None
        )
        pickup["descent_waypoint_count"] = goal_count
        start_count = lift_sections["start_retract_count"]
        if not start_count:
            raise RuntimeError(
                f"pickup part {pickup['part_id']} has no semantic lift boundary")
        pickup["lift_hover_waypoint_index"] = start_count - 1 if start_count else None
        pickup["lift_waypoint_count"] = start_count
    return {
        "schema_version": SCHEMA_VERSION,
        "kind": "motion_semantics",
        "motion_sha256": motion_sha256(motion_path),
        "pickups": pickups,
    }


def write_motion_semantics(paths: list[Any], motion_path: str | Path,
                           output_path: str | Path,
                           path_sections: dict[int, dict[str, int]]) -> dict[str, Any]:
    semantics = build_motion_semantics(paths, motion_path, path_sections)
    with Path(output_path).open("w", encoding="utf-8") as stream:
        json.dump(semantics, stream, indent=2)
        stream.write("\n")
    return semantics


def load_and_validate_semantics(log_dir: str | Path, paths: list[Any],
                                legacy_dir: str | Path) -> tuple[dict[str, Any], Path]:
    log_dir, legacy_dir = Path(log_dir), Path(legacy_dir)
    canonical = log_dir / "motion_semantics.json"
    source = canonical if canonical.exists() else legacy_dir / f"{log_dir.name}.json"
    if not source.exists():
        raise RuntimeError(
            f"no motion semantics for {log_dir.name}: expected {canonical} or {source}")
    with source.open("r", encoding="utf-8") as stream:
        semantics = json.load(stream)
    if semantics.get("schema_version") != SCHEMA_VERSION:
        raise RuntimeError(f"unsupported motion semantics schema in {source}")
    expected, actual = semantics.get("motion_sha256"), motion_sha256(log_dir / "motion.pkl")
    if expected != actual:
        raise RuntimeError(
            f"motion semantics hash mismatch for {source}: expected {expected}, got {actual}")
    records = semantics.get("pickups")
    if not isinstance(records, list) or not records:
        raise RuntimeError(f"motion semantics in {source} contain no pickups")
    discovered = discover_pickups(paths)
    expected_keys = {(p["actor"], p["part_id"], p["approach_motion_index"],
                      p["close_motion_index"], p["lift_motion_index"]) for p in discovered}
    record_keys = set()
    for record in records:
        required = ("actor", "part_id", "approach_motion_index", "grasp_waypoint_index",
                    "close_motion_index", "lift_motion_index", "lift_start_waypoint_index",
                    "hover_waypoint_index", "lift_hover_waypoint_index")
        if any(key not in record for key in required):
            raise RuntimeError(f"incomplete pickup record in {source}: {record}")
        actor, part_id = record["actor"], str(record["part_id"])
        ai, ci, li = (int(record[k]) for k in
                      ("approach_motion_index", "close_motion_index", "lift_motion_index"))
        if not (0 <= ai < ci < li < len(paths)):
            raise RuntimeError(f"invalid pickup motion ordering in {source}: {record}")
        approach, close, lift = paths[ai], paths[ci], paths[li]
        if not (approach[0] == actor and approach[1] == "arm" and approach[3] is None):
            raise RuntimeError(f"approach entry does not match semantics in {source}: {record}")
        if not (close[0] == actor and close[1] == "gripper" and close[4] == "close"):
            raise RuntimeError(f"close entry does not match semantics in {source}: {record}")
        if not (lift[0] == actor and lift[1] == "arm" and str(lift[3]) == part_id):
            raise RuntimeError(f"lift entry does not match semantics in {source}: {record}")
        grasp_i = int(record["grasp_waypoint_index"])
        if grasp_i != len(approach[2]) - 1:
            raise RuntimeError(f"grasp waypoint is not the approach endpoint in {source}: {record}")
        hover_i = record["hover_waypoint_index"]
        if hover_i is not None and not (0 <= int(hover_i) <= grasp_i):
            raise RuntimeError(f"invalid hover waypoint in {source}: {record}")
        lift_hover_i = record["lift_hover_waypoint_index"]
        if lift_hover_i is None or not (0 <= int(lift_hover_i) < len(lift[2])):
            raise RuntimeError(f"invalid lift hover waypoint in {source}: {record}")
        record_keys.add((actor, part_id, ai, ci, li))
    if record_keys != expected_keys:
        raise RuntimeError(
            f"pickup records in {source} do not exactly match motion.pkl: "
            f"records={sorted(record_keys)}, discovered={sorted(expected_keys)}")
    return semantics, source
