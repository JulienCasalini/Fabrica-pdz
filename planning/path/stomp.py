"""Pure-NumPy STOMP core (Stochastic Trajectory Optimization for Motion Planning).

No robot knowledge: the caller passes a per-state cost callable that already
closes over collision / singularity / length terms. Used as the *polish* stage
of `planning/robot/motion_plan_arm.py::recover_transport_path` - it is a local
optimizer, not an escape mechanism (the singularity-aware RRT re-plan handles
homotopy changes).

Reference: Kalakrishnan et al., "STOMP: Stochastic Trajectory Optimization for
Motion Planning", ICRA 2011.
"""

import time

import numpy as np


def _finite_difference_matrix(n):
    """(n x n) second-difference operator with the two endpoint rows clamped.

    Interior rows i are ``[.. 1 -2 1 ..]``; rows 0 and n-1 are unit rows so the
    fixed endpoints do not inject spurious acceleration cost / noise.
    """
    A = np.zeros((n, n))
    for i in range(1, n - 1):
        A[i, i - 1] = 1.0
        A[i, i] = -2.0
        A[i, i + 1] = 1.0
    A[0, 0] = 1.0
    A[n - 1, n - 1] = 1.0
    return A


def _smoothness_operators(n):
    """Return ``(R_inv, M)``.

    ``R = A.T @ A`` is the smoothness metric; ``R_inv`` is the noise covariance
    (shapes rollouts to respect the fixed endpoints); ``M`` is ``R_inv`` with
    every column scaled so its max-abs entry is ``1 / n`` - the STOMP update
    projector that keeps the mean update smooth and bounded.
    """
    A = _finite_difference_matrix(n)
    R = A.T @ A
    R_inv = np.linalg.inv(R)
    R_inv = 0.5 * (R_inv + R_inv.T)  # symmetrize away float asymmetry
    M = R_inv.copy()
    col_max = np.max(np.abs(M), axis=0)
    col_max[col_max == 0.0] = 1.0
    M = M / col_max[np.newaxis, :] / n
    return R_inv, M


def stomp_optimize(
    theta0,
    cost_state_fn,
    noise_stddev,
    rng,
    n_rollouts=16,
    n_iterations=40,
    lambda_=0.02,
    max_seconds=np.inf,
    joint_limits=None,
    convergence_tol=1e-4,
    verbose=False,
):
    """Smooth / de-singularize a seed path with STOMP.

    Parameters
    ----------
    theta0 : (N, D) array
        Seed path. Rows 0 and N-1 are the fixed endpoints and are never moved.
    cost_state_fn : callable((N, D)) -> (N,)
        Non-negative per-state cost. Called once per rollout per iteration.
    noise_stddev : float or (D,) array
        Per-joint exploration noise std-dev (rad), shaped by the smoothness
        covariance before it is added.
    rng : np.random.Generator
        Private generator (see the plan's Section 7 - never the global stream).
    n_rollouts, n_iterations, lambda_, convergence_tol : see module docstring.
    max_seconds : float
        Wall-clock budget for this call; on timeout the best-so-far is returned.
    joint_limits : (D, 2) array or None
        Hard ``[lower, upper]`` clip applied after every update and to every
        rollout.

    Returns
    -------
    (theta_best, info) : ((N, D) array, dict)
    """
    theta0 = np.asarray(theta0, dtype=float)
    if theta0.ndim != 2:
        raise ValueError(f"theta0 must be (N, D), got {theta0.shape}")
    n, d = theta0.shape
    if n < 3:
        return theta0.copy(), {
            "iterations": 0, "wall_time": 0.0, "converged": False,
            "timed_out": False, "seed_cost": None, "best_cost": None,
            "cost_history": [], "reason": "path too short to optimize",
        }

    stddev = np.broadcast_to(np.asarray(noise_stddev, dtype=float), (d,)).copy()
    if joint_limits is not None:
        joint_limits = np.asarray(joint_limits, dtype=float)
        assert joint_limits.shape == (d, 2), joint_limits.shape
        lo, hi = joint_limits[:, 0], joint_limits[:, 1]
    else:
        lo = hi = None

    def clip(theta):
        if lo is None:
            return theta
        return np.clip(theta, lo, hi)

    def total_cost(theta):
        return float(np.sum(cost_state_fn(theta)))

    R_inv, M = _smoothness_operators(n)
    # interior-only covariance so sampled noise is exactly zero at the endpoints
    cov = R_inv.copy()
    cov[0, :] = cov[:, 0] = 0.0
    cov[-1, :] = cov[:, -1] = 0.0

    start = time.time()
    theta_iter = clip(theta0.copy())
    theta_iter[0], theta_iter[-1] = theta0[0], theta0[-1]

    seed_cost = total_cost(theta0)
    best_cost = total_cost(theta_iter)
    best_theta = theta_iter.copy()
    cost_history = [best_cost]
    converged = timed_out = False
    it = 0

    for it in range(1, n_iterations + 1):
        if time.time() - start >= max_seconds:
            timed_out = True
            it -= 1
            break

        eps = np.zeros((n_rollouts, n, d))
        for k in range(n_rollouts):
            for j in range(d):
                # cov is PSD-singular by construction (zero endpoint rows/cols);
                # that is intentional - it forces exactly-zero endpoint noise.
                eps[k, :, j] = stddev[j] * rng.multivariate_normal(
                    np.zeros(n), cov, check_valid="ignore",
                )
        eps[:, 0, :] = 0.0
        eps[:, -1, :] = 0.0

        S = np.zeros((n_rollouts, n))
        for k in range(n_rollouts):
            theta_k = clip(theta_iter + eps[k])
            theta_k[0], theta_k[-1] = theta_iter[0], theta_iter[-1]
            S[k] = np.asarray(cost_state_fn(theta_k), dtype=float)

        s_min = S.min(axis=0)
        s_max = S.max(axis=0)
        span = s_max - s_min
        span[span < 1e-12] = 1e-12
        P = np.exp(-(S - s_min[np.newaxis, :]) / (lambda_ * span[np.newaxis, :]))
        P /= P.sum(axis=0)[np.newaxis, :]  # normalize over rollouts

        dtheta = np.einsum("ki,kij->ij", P, eps)  # (n, d)
        dtheta = M @ dtheta
        dtheta[0] = dtheta[-1] = 0.0

        theta_iter = clip(theta_iter + dtheta)
        theta_iter[0], theta_iter[-1] = theta0[0], theta0[-1]

        cur_cost = total_cost(theta_iter)
        cost_history.append(cur_cost)
        if cur_cost < best_cost:
            best_cost = cur_cost
            best_theta = theta_iter.copy()

        step = float(np.linalg.norm(dtheta))
        if verbose:
            print(f"[stomp] it={it:3d} cost={cur_cost:.4f} "
                  f"best={best_cost:.4f} |dtheta|={step:.5f}")
        if step < convergence_tol:
            converged = True
            break

    info = {
        "iterations": it,
        "wall_time": round(time.time() - start, 3),
        "converged": converged,
        "timed_out": timed_out,
        "seed_cost": seed_cost,
        "best_cost": best_cost,
        "cost_history": cost_history,
    }
    return best_theta, info


def resample_path(path, n):
    """Resample an (M, D) polyline to ``n`` rows by cumulative-chord arc length.

    Endpoints are preserved exactly. Used to put a seed / re-planned path on the
    fixed STOMP timestep grid before optimization.
    """
    path = np.asarray(path, dtype=float)
    m = path.shape[0]
    if m == n:
        return path.copy()
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] <= 0.0:
        return np.repeat(path[:1], n, axis=0)
    s /= s[-1]
    target = np.linspace(0.0, 1.0, n)
    out = np.empty((n, path.shape[1]))
    for j in range(path.shape[1]):
        out[:, j] = np.interp(target, s, path[:, j])
    out[0], out[-1] = path[0], path[-1]
    return out
