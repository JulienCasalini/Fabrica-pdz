import json
from pathlib import Path

import mujoco
import numpy as np

from planning.tools.run_mujoco_fixture_relocation import (
    MAX_XY_M,
    MAX_YAW_DEG,
    board_world_pose,
    build_model,
    iter_motion_frames,
    sample_board_delta,
)


def test_sampler_respects_requested_envelope():
    rng = np.random.default_rng(7)
    samples = [sample_board_delta(rng, MAX_XY_M, MAX_YAW_DEG) for _ in range(100)]
    assert all(abs(dx) <= MAX_XY_M and abs(dy) <= MAX_XY_M for dx, dy, _ in samples)
    assert all(abs(yaw) <= np.radians(MAX_YAW_DEG) for _, _, yaw in samples)


def test_board_pose_composes_world_translation_and_yaw(tmp_path: Path):
    nominal = {"board_origin": {"world": {
        "position_m": [1.0, 2.0, 3.0], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0]}}}
    pose_file = tmp_path / "nominal.json"
    pose_file.write_text(json.dumps(nominal))
    pos, quat = board_world_pose(pose_file, 0.1, -0.15, np.pi / 2)
    np.testing.assert_allclose(pos, [1.1, 1.85, 3.0])
    np.testing.assert_allclose(quat, [np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)])


def test_mujoco_model_and_executor_motion_stream_are_valid():
    model = build_model()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    motion = [
        ["hold", "arm", [[0.0] * 7, [1.0] * 7], None, "test"],
        ["move", "arm", [[2.0] * 7], None, "test"],
    ]
    frames = list(iter_motion_frames(motion, stride=1))
    assert len(frames) == 3
    np.testing.assert_allclose(frames[-1][0], np.ones(7))
    np.testing.assert_allclose(frames[-1][1], np.full(7, 2.0))
