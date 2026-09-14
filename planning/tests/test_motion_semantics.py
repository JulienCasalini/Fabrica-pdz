import hashlib
import json
import pickle

import pytest

from planning.utils.motion_semantics import build_motion_semantics, load_and_validate_semantics


def _paths():
    q = [[0.0] * 7, [0.1] * 7]
    return [
        ["move", "arm", q, None, "switch"],
        ["move", "gripper", 0.4, None, "close"],
        ["move", "arm", q, "3", "transport"],
    ]


def _write_fixture(tmp_path, mutate=None):
    paths = _paths()
    motion = tmp_path / "motion.pkl"
    motion.write_bytes(pickle.dumps(paths))
    digest = hashlib.sha256(motion.read_bytes()).hexdigest()
    record = {
        "actor": "move", "part_id": "3", "approach_motion_index": 0,
        "hover_waypoint_index": 0, "grasp_waypoint_index": 1,
        "close_motion_index": 1, "lift_motion_index": 2,
        "lift_start_waypoint_index": 0, "lift_hover_waypoint_index": 1,
    }
    semantics = {"schema_version": 1, "kind": "motion_semantics",
                 "motion_sha256": digest, "pickups": [record]}
    if mutate:
        mutate(semantics)
    (tmp_path / "motion_semantics.json").write_text(json.dumps(semantics))
    return paths


def test_load_valid_semantics(tmp_path):
    paths = _write_fixture(tmp_path)
    semantics, source = load_and_validate_semantics(tmp_path, paths, tmp_path / "legacy")
    assert semantics["pickups"][0]["part_id"] == "3"
    assert source.name == "motion_semantics.json"


def test_rejects_stale_hash(tmp_path):
    paths = _write_fixture(tmp_path, lambda s: s.update(motion_sha256="bad"))
    with pytest.raises(RuntimeError, match="hash mismatch"):
        load_and_validate_semantics(tmp_path, paths, tmp_path / "legacy")


def test_rejects_malformed_record(tmp_path):
    paths = _write_fixture(tmp_path, lambda s: s["pickups"][0].pop("close_motion_index"))
    with pytest.raises(RuntimeError, match="incomplete pickup record"):
        load_and_validate_semantics(tmp_path, paths, tmp_path / "legacy")


def test_build_semantics_preserves_hover_and_lift_boundaries(tmp_path):
    paths = _paths()
    motion = tmp_path / "motion.pkl"
    motion.write_bytes(pickle.dumps(paths))
    sections = {
        0: {"start_retract_count": 0, "core_count": 1, "goal_retract_count": 1},
        2: {"start_retract_count": 2, "core_count": 0, "goal_retract_count": 0},
    }

    semantics = build_motion_semantics(paths, motion, sections)
    pickup = semantics["pickups"][0]
    assert pickup["hover_waypoint_index"] == 1
    assert pickup["lift_hover_waypoint_index"] == 1
