"""Plain-script checks for planning/path/stomp.py.

Run:  python -m planning.tests.test_stomp
"""

import os
import sys

project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
)
sys.path.append(project_base_dir)

import numpy as np

from planning.path.stomp import stomp_optimize, resample_path


def _seed_path(n=40, d=3, rng=None):
    rng = rng or np.random.default_rng(0)
    start = np.zeros(d)
    goal = np.ones(d)
    line = np.linspace(0.0, 1.0, n)[:, None] * (goal - start) + start
    line[1:-1] += 0.3 * rng.standard_normal((n - 2, d))  # wiggly interior
    return line, start, goal


def _quadratic_cost(target):
    def fn(theta):
        return np.sum((theta - target) ** 2, axis=1)
    return fn


def test_cost_decreases_and_endpoints_fixed():
    theta0, start, goal = _seed_path()
    target = np.full(theta0.shape[1], 0.5)
    cost = _quadratic_cost(target)
    seed_sum = float(np.sum(cost(theta0)))
    best, info = stomp_optimize(
        theta0, cost, noise_stddev=0.1, rng=np.random.default_rng(42),
        n_rollouts=12, n_iterations=30, max_seconds=30,
    )
    assert info["best_cost"] < seed_sum, (info["best_cost"], seed_sum)
    assert np.allclose(best[0], start) and np.allclose(best[-1], goal)
    assert best.shape == theta0.shape
    print(f"  cost {seed_sum:.3f} -> {info['best_cost']:.3f} in "
          f"{info['iterations']} it  OK")


def test_determinism():
    theta0, _, _ = _seed_path()
    cost = _quadratic_cost(np.full(theta0.shape[1], 0.5))
    kw = dict(cost_state_fn=cost, noise_stddev=0.1, n_rollouts=8,
              n_iterations=15, max_seconds=30)
    a, _ = stomp_optimize(theta0, rng=np.random.default_rng(7), **kw)
    b, _ = stomp_optimize(theta0, rng=np.random.default_rng(7), **kw)
    assert np.array_equal(a, b), np.abs(a - b).max()
    print("  identical rng -> byte-identical output  OK")


def test_joint_limits_respected():
    theta0, _, _ = _seed_path()
    d = theta0.shape[1]
    limits = np.tile([-0.2, 1.2], (d, 1))
    cost = _quadratic_cost(np.full(d, 5.0))  # pulls hard past the upper limit
    best, _ = stomp_optimize(
        theta0, cost, noise_stddev=0.2, rng=np.random.default_rng(3),
        n_rollouts=10, n_iterations=25, joint_limits=limits, max_seconds=30,
    )
    assert best.min() >= -0.2 - 1e-9 and best.max() <= 1.2 + 1e-9
    print("  joint-limit clip respected  OK")


def test_resample_preserves_endpoints():
    path = np.cumsum(np.random.default_rng(0).standard_normal((17, 4)), axis=0)
    out = resample_path(path, 50)
    assert out.shape == (50, 4)
    assert np.allclose(out[0], path[0]) and np.allclose(out[-1], path[-1])
    back = resample_path(out, 17)
    assert np.allclose(back[0], path[0]) and np.allclose(back[-1], path[-1])
    print("  resample_path preserves endpoints  OK")


def main():
    for fn in (
        test_cost_decreases_and_endpoints_fixed,
        test_determinism,
        test_joint_limits_respected,
        test_resample_preserves_endpoints,
    ):
        print(fn.__name__)
        fn()
    print("all stomp checks passed")


if __name__ == "__main__":
    main()
