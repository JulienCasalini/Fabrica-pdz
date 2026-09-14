import hashlib

import pytest

from planning.tools.detect_legacy_pickup_boundaries import validate_manifest_hash


def test_validate_manifest_hash_accepts_matching_motion(tmp_path):
    motion = tmp_path / "motion.pkl"
    motion.write_bytes(b"nominal motion")
    manifest = {"motion_sha256": hashlib.sha256(b"nominal motion").hexdigest()}

    validate_manifest_hash(manifest, motion)


def test_validate_manifest_hash_rejects_changed_motion(tmp_path):
    motion = tmp_path / "motion.pkl"
    motion.write_bytes(b"changed motion")
    manifest = {"motion_sha256": hashlib.sha256(b"nominal motion").hexdigest()}

    with pytest.raises(RuntimeError, match="hash mismatch"):
        validate_manifest_hash(manifest, motion)
