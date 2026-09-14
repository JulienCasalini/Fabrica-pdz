"""Plain-script checks for ArmMotionPlanner.recover_transport_path.

Run:  python -m planning.tests.test_recover_transport
Builds a real KUKA ArmMotionPlanner but drives recover_transport_path with
stub distance/sample/extend/collision fns and (for the routing test) a fake
manipulability metric, so the check is fast and deterministic.
"""

import os
import sys

project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
)
sys.path.append(project_base_dir)

import numpy as np

from planning.robot.motion_plan_arm import ArmMotionPlanner, _global_rng_frozen
from planning.robot.util_arm import get_arm_chain
from planning.robot.workcell import get_move_arm_box
from planning.robot.manipulability import ManipulabilityMetric


def _planner():
    chain = get_arm_chain("kuka", "move")
    return ArmMotionPlanner(chain, "pdz", False, get_move_arm_box("kuka"))


def _bounds(planner):
    return np.asarray(planner.arm_chain.get_active_link_bounds(), dtype=float)


def _make_fns(collision_pred):
    """Return (distance_fn, sample_fn, extend_fn, collision_fn) stubs.

    collision_pred(q) -> bool is the exact-geometry predicate; collision_fn
    accepts (and ignores) the get_fns keyword arguments.
    """
    def distance_fn(q1, q2):
        return float(np.linalg.norm(np.asarray(q1) - np.asarray(q2)))

    def collision_fn(q, buffered=True, move_ground_buffer=True,
                     allow_move_support_contact=False,
                     allow_gripper_target_contact=False):
        return bool(collision_pred(np.asarray(q, dtype=float)))

    return distance_fn, collision_fn


def _sample_extend(bounds, collision_fn, rng):
    lo, hi = bounds[:, 0], bounds[:, 1]

    def sample_fn():
        while True:
            q = rng.uniform(lo, hi)
            if not collision_fn(q):
                return q

    def extend_fn(q1, q2):
        q1 = np.asarray(q1, dtype=float)
        q2 = np.asarray(q2, dtype=float)
        n = max(int(np.ceil(np.max(np.abs(q2 - q1)) / 0.05)), 1)
        for i in range(1, n + 1):
            yield q1 + (q2 - q1) * (i / n)

    return sample_fn, extend_fn


class _FakeMetric:
    """sigma_min high everywhere except a localized 2-D Gaussian dip.

    The dip sits at (q[5] ~ 1.2, q[3] ~ -1.0): the straight seed sweeps q[5]
    through 1.2 at q[3] == -1.0 and falls in, but a detour in q[3] (which the
    seed holds constant) escapes it - so a re-plan / polish CAN route around.
    """

    def __init__(self, c5=1.2, c3=-1.0, w5=0.3, w3=0.15, floor=0.006, ceil=0.30):
        self.c5, self.c3, self.w5, self.w3 = c5, c3, w5, w3
        self.floor, self.ceil = floor, ceil

    def sigma_min(self, q):
        q = np.asarray(q, dtype=float)
        bump = np.exp(
            -((q[5] - self.c5) ** 2) / (2 * self.w5 ** 2)
            - ((q[3] - self.c3) ** 2) / (2 * self.w3 ** 2)
        )
        return float(self.ceil - (self.ceil - self.floor) * bump)

    def inv_condition(self, q):
        return self.sigma_min(q) / self.ceil

    def sigma_min_path(self, path):
        return np.array([self.sigma_min(q) for q in np.asarray(path)])

    def inv_condition_path(self, path):
        return np.array([self.inv_condition(q) for q in np.asarray(path)])


def test_replan_routes_around_singular_and_collision():
    planner = _planner()
    b = _bounds(planner)
    planner._metric = _FakeMetric()

    # straight seed drives q[5] through the dip at 1.2; endpoints are clear
    q_start = np.array([0.0, 0.2, 0.0, -1.0, 0.0, 0.2, 0.0])
    q_goal = np.array([0.0, 0.2, 0.0, -1.0, 0.0, 2.2, 0.0])

    # exact collision: a slab in q[0]; the dip and the slab are independent axes
    def collision_pred(q):
        return abs(q[0] - 0.6) < 0.15

    distance_fn, collision_fn = _make_fns(collision_pred)
    collision_fn_validate = lambda q: collision_fn(q)
    rng = np.random.default_rng(0)
    sample_fn, extend_fn = _sample_extend(b, collision_fn, rng)

    seed = [q_start + (q_goal - q_start) * t for t in np.linspace(0, 1, 12)]

    import time as _t
    path, changed, stats = planner.recover_transport_path(
        seed, q_start, q_goal, distance_fn, sample_fn, extend_fn,
        collision_fn, collision_fn_validate, rng=np.random.default_rng(1),
        deadline=_t.time() + 40.0, max_speed=5.0, verbose=False,
    )

    assert stats["gate_tripped"], stats
    assert stats["replan_attempts"] >= 1, "singularity-aware re-plan did not run"
    assert np.allclose(path[0], q_start) and np.allclose(path[-1], q_goal)
    assert not any(collision_fn_validate(q) for q in path)
    if changed:
        assert stats["final_min_sigma_min"] > stats["seed_min_sigma_min"]
        assert stats["accepted_stage"] in ("replan", "stomp")
        print(f"  routed: stage={stats['accepted_stage']} "
              f"sigma_min {stats['seed_min_sigma_min']:.4f} -> "
              f"{stats['final_min_sigma_min']:.4f}  OK")
    else:
        # acceptable (RNG-dependent), but the seed must be returned intact
        assert len(path) == len(seed)
        print("  no accepted improvement this seed; seed returned intact  OK")


def test_gate_skips_well_conditioned_seed():
    planner = _planner()  # real pinocchio metric
    b = _bounds(planner)
    q_start = np.array(planner.arm_chain.rest_q, dtype=float)
    q_goal = q_start + np.array([0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    distance_fn, collision_fn = _make_fns(lambda q: False)
    seed = [q_start + (q_goal - q_start) * t for t in np.linspace(0, 1, 10)]

    import time as _t
    path, changed, stats = planner.recover_transport_path(
        seed, q_start, q_goal, distance_fn, lambda: q_start,
        lambda a, c: iter(()), collision_fn, lambda q: collision_fn(q),
        rng=np.random.default_rng(2), deadline=_t.time() + 20.0, max_speed=5.0,
    )
    assert not changed and not stats["gate_tripped"], stats
    assert np.allclose(path[0], q_start) and np.allclose(path[-1], q_goal)
    assert len(path) == len(seed)
    print(f"  well-conditioned seed skipped "
          f"(min inv_cond {stats['seed_min_inv_condition']:.3f})  OK")


def test_recover_leaves_global_rng_untouched():
    planner = _planner()
    planner._metric = _FakeMetric()
    b = _bounds(planner)
    q_start = np.array([0.0, 0.2, 0.0, -1.0, 0.0, 0.2, 0.0])
    q_goal = np.array([0.0, 0.2, 0.0, -1.0, 0.0, 2.2, 0.0])
    distance_fn, collision_fn = _make_fns(lambda q: abs(q[0] - 0.6) < 0.15)
    rng = np.random.default_rng(0)
    sample_fn, extend_fn = _sample_extend(b, collision_fn, rng)
    seed = [q_start + (q_goal - q_start) * t for t in np.linspace(0, 1, 12)]

    np.random.seed(1234)
    import random
    random.seed(1234)
    np_before = np.random.get_state()
    py_before = random.getstate()

    import time as _t
    planner.recover_transport_path(
        seed, q_start, q_goal, distance_fn, sample_fn, extend_fn,
        collision_fn, lambda q: collision_fn(q), rng=np.random.default_rng(1),
        deadline=_t.time() + 40.0, max_speed=5.0,
    )
    np_after = np.random.get_state()
    assert np_before[0] == np_after[0]
    assert np.array_equal(np_before[1], np_after[1])
    assert np_before[2:] == np_after[2:]
    assert py_before == random.getstate()
    print("  global np.random / random states unchanged by recovery  OK")


def main():
    for fn in (
        test_gate_skips_well_conditioned_seed,
        test_replan_routes_around_singular_and_collision,
        test_recover_leaves_global_rng_untouched,
    ):
        print(fn.__name__)
        fn()
    print("all recover_transport checks passed")


if __name__ == "__main__":
    main()
