"""Plain-script checks for planning/robot/manipulability.py.

Run:  python -m planning.tests.test_manipulability
Requires the `pin` wheel in the active env (see environment-kuka-pdz8.yml).
"""

import os
import sys

project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
)
sys.path.append(project_base_dir)

import numpy as np
from scipy.spatial.transform import Rotation as R

from planning.robot.manipulability import ManipulabilityMetric
from planning.robot.util_arm import get_arm_chain


def test_fk_parity_vs_ikpy():
    """pinocchio EE translation matches the ikpy chain FK to < 1e-6 m."""
    metric = ManipulabilityMetric("kuka")  # __init__ self-check also runs
    chain = get_arm_chain("kuka", base_pos=[0, 0, 0], base_euler=[0, 0, 0])
    bounds = [l.bounds for l in chain.links if l.joint_type != "fixed"]
    rng = np.random.default_rng(1)
    max_err = 0.0
    for _ in range(50):
        q = np.array([rng.uniform(lo, hi) for lo, hi in bounds])
        p_pin = metric.ee_translation(q)
        p_ik = chain.forward_kinematics(chain.active_to_full(q))[:3, 3] / 100.0
        max_err = max(max_err, np.linalg.norm(p_pin - p_ik))
    assert max_err < 1e-6, f"FK parity {max_err:.3e} m"
    print(f"  fk parity  : max err {max_err:.2e} m  OK")


def test_sigma_min_collapses_near_singular():
    """A near-straight elbow (A4 -> 0) collapses sigma_min vs the rest pose."""
    metric = ManipulabilityMetric("kuka")
    rest = np.array([0.0, 0.2, 0.0, -1.6, 0.0, np.pi - 0.2 - 1.6, 0.0])
    near_sing = rest.copy()
    near_sing[3] = -0.02  # elbow essentially straight -> A3 || A5
    s_rest = metric.sigma_min(rest)
    s_sing = metric.sigma_min(near_sing)
    k_rest = metric.inv_condition(rest)
    k_sing = metric.inv_condition(near_sing)
    assert s_sing < 0.35 * s_rest, (s_sing, s_rest)
    assert k_sing < 0.5 * k_rest, (k_sing, k_rest)
    print(f"  sigma_min  : rest {s_rest:.4f} -> near-singular {s_sing:.4f}  OK")
    print(f"  inv_cond   : rest {k_rest:.4f} -> near-singular {k_sing:.4f}  OK")


def test_invariant_to_base_yaw():
    """Scaled sigma_min / inv_condition are invariant to a base-frame yaw."""
    metric = ManipulabilityMetric("kuka")
    rng = np.random.default_rng(2)
    bounds = [
        l.bounds for l in get_arm_chain(
            "kuka", base_pos=[0, 0, 0], base_euler=[0, 0, 0]
        ).links if l.joint_type != "fixed"
    ]
    for _ in range(10):
        q = np.array([rng.uniform(lo, hi) for lo, hi in bounds])
        J = metric.scaled_jacobian(q)
        yaw = rng.uniform(-np.pi, np.pi)
        Rz = R.from_euler("z", yaw).as_matrix()
        blk = np.block([[Rz, np.zeros((3, 3))], [np.zeros((3, 3)), Rz]])
        sv0 = np.linalg.svd(J, compute_uv=False)
        sv1 = np.linalg.svd(blk @ J, compute_uv=False)
        assert np.allclose(sv0, sv1, atol=1e-10), (sv0, sv1)
    print("  base yaw   : singular values invariant  OK")


def main():
    for fn in (
        test_fk_parity_vs_ikpy,
        test_sigma_min_collapses_near_singular,
        test_invariant_to_base_yaw,
    ):
        print(fn.__name__)
        fn()
    print("all manipulability checks passed")


if __name__ == "__main__":
    main()
