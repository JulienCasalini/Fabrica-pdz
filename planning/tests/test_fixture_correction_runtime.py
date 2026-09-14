import unittest

import numpy as np

from planning.patch_motion_for_fixture_correction import (
    _check_collision,
    _resolve_pose_near_reference,
)


class FakeChain:
    def __init__(self, pose):
        self.pose = pose

    def active_from_full(self, q):
        return np.asarray(q)

    def active_to_full(self, q):
        return np.asarray(q)

    def get_active_link_bounds(self):
        return [(-10.0, 10.0)] * 7

    def forward_kinematics(self, q):
        return self.pose


class FakePlanner:
    def __init__(self, ik_result=None, collides=False):
        self.ik_result = ik_result
        self.collides = collides

    def inverse_kinematics(self, *args, **kwargs):
        return self.ik_result

    def get_fns(self, *args, **kwargs):
        return None, None, None, lambda q: self.collides


class RuntimeFailureTests(unittest.TestCase):
    def setUp(self):
        self.pose = np.eye(4)
        self.chain = FakeChain(self.pose)

    def test_ik_failure_aborts(self):
        with self.assertRaisesRegex(RuntimeError, "IK failed"):
            _resolve_pose_near_reference(
                FakePlanner(None), self.chain, self.pose, np.zeros(7),
                part_id="x", motion_type="move", label="hover")

    def test_branch_drift_aborts(self):
        with self.assertRaisesRegex(RuntimeError, "branch drift"):
            _resolve_pose_near_reference(
                FakePlanner(np.full(7, 3.0)), self.chain, self.pose, np.zeros(7),
                part_id="x", motion_type="move", label="hover")

    def test_collision_aborts(self):
        with self.assertRaisesRegex(RuntimeError, "collision"):
            _check_collision(
                FakePlanner(collides=True), np.zeros((2, 7)), 0.5,
                part_id="x", motion_type="move", label="descent")


if __name__ == "__main__":
    unittest.main()
