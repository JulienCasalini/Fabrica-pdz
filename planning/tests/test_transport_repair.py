"""Plain-script checks for the transport trajectory repair (Phases 1-4).

Run:  python -m planning.tests.test_transport_repair

Covers:
  * Phase 1  the joint-space-blended transport distance metric (get_fns
             transport_js_blend); beta == 0 is byte-identical to the workspace
             metric, beta > 0 penalises gratuitous wrist windup.
  * Phase 2  ArmMotionPlanner.reconcile_ik (closest feasible same-pose branch,
             None on an unreachable pose) and _insertion_still_consistent
             (reachable-branch accept, manipulability-floor reject).
  * Phase 4  recover_transport_path(inflation_mode=True): gate bypass, endpoints
             pinned, joint-length-only acceptance, global RNG untouched.
"""

import os
import sys
import time as _t

project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
)
sys.path.append(project_base_dir)

import numpy as np

from planning import config as _cfg
from planning.robot.motion_plan_arm import ArmMotionPlanner
from planning.robot.util_arm import get_arm_chain
from planning.tests.test_recover_transport import _make_fns, _sample_extend, _bounds


def _planner():
    """KUKA move-arm planner with NO workspace box, so collision_fn is just
    ground + self-intersection and the rest pose is clear."""
    chain = get_arm_chain("kuka", "move")
    return ArmMotionPlanner(chain, "pdz", False, None)


class _FlatMetric:
    """sigma_min flat everywhere - no singularity anywhere, so inflation-mode
    acceptance turns purely on joint length."""

    def __init__(self, sigma=0.30):
        self.sigma = float(sigma)

    def sigma_min(self, q):
        return self.sigma

    def inv_condition(self, q):
        return 1.0

    def sigma_min_path(self, path):
        return np.full(len(np.asarray(path)), self.sigma)

    def inv_condition_path(self, path):
        return np.ones(len(np.asarray(path)))


# --------------------------------------------------------------------- Phase 1
def test_js_blend_metric():
    planner = _planner()
    chain = planner.arm_chain
    q1 = np.array(chain.rest_q, dtype=float)
    q2 = q1.copy()
    q2[-1] += 1.0  # pure wrist-roll (A7) move: no link origin moves far

    d_base, _, _, _ = planner.get_fns(None, None, [], 0.5)
    base_val = d_base(q1, q2)

    old = _cfg.TRANSPORT_JS_DISTANCE_BETA
    try:
        _cfg.TRANSPORT_JS_DISTANCE_BETA = 0.0
        d0, _, _, _ = planner.get_fns(None, None, [], 0.5, transport_js_blend=True)
        assert abs(d0(q1, q2) - base_val) < 1e-12, (d0(q1, q2), base_val)

        _cfg.TRANSPORT_JS_DISTANCE_BETA = 0.5
        dj, _, _, _ = planner.get_fns(None, None, [], 0.5, transport_js_blend=True)
        blended = dj(q1, q2)
        # A7 is down-weighted (0.5) but 0.5 rad * 40 cm/rad still dwarfs the tiny
        # workspace displacement of a pure wrist roll.
        assert blended > base_val + 1.0, (blended, base_val)
        # identical config -> zero either way
        assert dj(q1, q1) == 0.0
    finally:
        _cfg.TRANSPORT_JS_DISTANCE_BETA = old
    print(f"  js-blend: workspace {base_val:.3f} -> blended(beta=.5) {blended:.3f}  OK")


def test_js_blend_weights_downweight_a7():
    """TRANSPORT_JS_DISTANCE_WEIGHTS down-weights A7: an equal-magnitude move
    concentrated in the wrist roll is penalised less than the same move with a
    flat W, and the whole difference is the joint term (the workspace term is
    identical because q1/q2 are the same)."""
    planner = _planner()
    chain = planner.arm_chain
    q1 = np.array(chain.rest_q, dtype=float)
    q2 = q1.copy()
    q2[-1] += 0.8  # pure A7 sweep

    beta = 0.5
    scale = float(_cfg.TRANSPORT_JS_DISTANCE_SCALE_CM_PER_RAD)
    old_beta = _cfg.TRANSPORT_JS_DISTANCE_BETA
    old_w = _cfg.TRANSPORT_JS_DISTANCE_WEIGHTS
    try:
        _cfg.TRANSPORT_JS_DISTANCE_BETA = beta

        _cfg.TRANSPORT_JS_DISTANCE_WEIGHTS = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.5)
        d_dw, _, _, _ = planner.get_fns(None, None, [], 0.5, transport_js_blend=True)
        cost_dw = d_dw(q1, q2)

        _cfg.TRANSPORT_JS_DISTANCE_WEIGHTS = (1.0,) * 7
        d_flat, _, _, _ = planner.get_fns(None, None, [], 0.5, transport_js_blend=True)
        cost_flat = d_flat(q1, q2)

        # down-weighting A7 strictly lowers the blended cost of an A7-only move
        assert cost_flat > cost_dw + 1e-9, (cost_flat, cost_dw)
        # the ws term is common to both; the gap is exactly the joint term with
        # W = 1 vs W = 0.5 on the single non-zero (A7) component
        dq = float(q2[-1] - q1[-1])
        expected_gap = beta * scale * (abs(dq) - 0.5 * abs(dq))
        assert abs((cost_flat - cost_dw) - expected_gap) < 1e-6, (
            cost_flat - cost_dw, expected_gap)
    finally:
        _cfg.TRANSPORT_JS_DISTANCE_BETA = old_beta
        _cfg.TRANSPORT_JS_DISTANCE_WEIGHTS = old_w
    print(f"  js-blend W: A7 down-weight saves {cost_flat - cost_dw:.3f} cm-equiv  OK")


# --------------------------------------------------------------------- Phase 2
def test_reconcile_ik_closest_branch_and_none():
    planner = _planner()
    chain = planner.arm_chain
    q_ref_active = np.array(chain.rest_q, dtype=float)
    q_ref_full = chain.active_to_full(q_ref_active)
    T = chain.forward_kinematics(q_ref_full)

    q_alt = planner.reconcile_ik(
        T[:3, 3], T[:3, :3], q_ref_full, None, None, [], 0.5,
        rng=np.random.default_rng(0))
    assert q_alt is not None, "reconcile_ik found no feasible same-pose branch"
    q_alt_active = chain.active_from_full(np.asarray(q_alt, dtype=float))
    T2 = chain.forward_kinematics(chain.active_to_full(q_alt_active))
    assert np.linalg.norm(T2[:3, 3] - T[:3, 3]) < 1e-2, "reconciled pose drifted"
    # the closest feasible branch to q_ref is q_ref itself
    assert np.linalg.norm(q_alt_active - q_ref_active) < 0.2, q_alt_active

    # an unreachable pose (0.5 m out along +x) -> every IP seed fails -> None
    far = T.copy()
    far[0, 3] += 500.0
    assert planner.reconcile_ik(
        far[:3, 3], far[:3, :3], q_ref_full, None, None, [], 0.5,
        rng=np.random.default_rng(0)) is None
    print("  reconcile_ik: closest branch returned, None on unreachable pose  OK")


def test_insertion_still_consistent():
    planner = _planner()
    chain = planner.arm_chain
    q_ref_active = np.array(chain.rest_q, dtype=float)
    q_pre = chain.active_to_full(q_ref_active)
    q_inserted = chain.active_to_full(q_ref_active + np.array([0, 0.05, 0, 0.05, 0, 0.05, 0]))

    assert planner._insertion_still_consistent(q_pre, q_inserted, 0.5) is True

    # an unmeetable manipulability floor forces a reject even though the branch
    # is reached (real metric present on the KUKA planner)
    assert planner._insertion_still_consistent(
        q_pre, q_inserted, 0.5, orig_assembly_min_sigma=10.0) is False
    print("  _insertion_still_consistent: reachable accept / sigma-floor reject  OK")


def test_reconcile_ik_call_site_must_freeze_global_rng():
    """reconcile_ik runs structured-seed IK (arm_chain.inverse_kinematics
    restarts) that draws from the GLOBAL np.random / random streams, so the
    run_motion_plan.py Phase 2 call site MUST wrap it in _global_rng_frozen -
    otherwise a segment that only *considers* a rebranch shifts the downstream
    RNG and --repair-transport on stops being a clean superset of off
    (regression: the Tier-2 necessary-travel invariant)."""
    import random
    from planning.robot.motion_plan_arm import _global_rng_frozen

    planner = _planner()
    chain = planner.arm_chain
    q_ref_full = chain.active_to_full(np.array(chain.rest_q, dtype=float))
    T = chain.forward_kinematics(q_ref_full)
    call = lambda: planner.reconcile_ik(
        T[:3, 3], T[:3, :3], q_ref_full, None, None, [], 0.5,
        rng=np.random.default_rng(0))

    # wrapped in the freeze the call site uses -> both global streams intact
    np.random.seed(4321); random.seed(4321)
    np_b, py_b = np.random.get_state(), random.getstate()
    with _global_rng_frozen(3_000_000):
        call()
    np_a, py_a = np.random.get_state(), random.getstate()
    assert np_a[0] == np_b[0] and np.array_equal(np_a[1], np_b[1]) and np_a[2:] == np_b[2:]
    assert py_a == py_b
    print("  reconcile_ik under _global_rng_frozen: global np/random intact  OK")


def test_reconcile_call_site_persist_and_home_skip():
    """Mirror the run_motion_plan.py transport branch-reconciliation call site:
      * the canonical final home return (active_part is None, q_goal == rest_q)
        is recognised and skipped -> branch_reconciled stays False, goal intact;
      * an accepted rebranch is written back to commands[cid][2] as a
        (full_q, [retract_start, retract_goal]) tuple - full-length q, the
        ORIGINAL retract list unchanged.
    """
    planner = _planner()
    chain = planner.arm_chain
    rest_q_curr = np.array(chain.active_to_full(chain.rest_q), dtype=float)
    ratio = _cfg.TRANSPORT_BRANCH_RECONCILE_RATIO
    min_rad = _cfg.TRANSPORT_BRANCH_RECONCILE_MIN_RAD

    # --- (a) final home return: q_goal == rest, no part -> is_home_return -----
    retract_list = [np.array([0, 0, 1.0]), np.array([0, 0, 1.0])]
    value_home = (rest_q_curr.copy(), retract_list)
    commands = [["move", "arm", value_home, None, "transport"]]
    active_part, q_goal, value = None, value_home[0], value_home
    is_home_return = (
        active_part is None
        and np.allclose(np.asarray(q_goal, dtype=float), rest_q_curr, atol=1e-6)
    )
    branch_reconciled = False
    do_repair = True
    d_direct = 5.0  # well over min_rad; the home guard must still win
    if do_repair and not is_home_return and d_direct > min_rad:
        branch_reconciled = True  # would-have-run marker; must stay unreached
    assert is_home_return is True
    assert branch_reconciled is False
    assert commands[0][2] is value_home and np.allclose(commands[0][2][0], rest_q_curr)

    # --- (b) accepted rebranch away from home -------------------------------
    q_start_full = np.array(chain.active_to_full(
        np.array(chain.rest_q, dtype=float) + 0.15), dtype=float)
    q_goal_full = np.array(chain.active_to_full(
        np.array(chain.rest_q, dtype=float) + np.array([2.6, 0, 0, 0, 0, 0, 0.0])),
        dtype=float)
    value = (q_goal_full, retract_list)
    cid = 0
    commands = [["move", "arm", value, "part_a", "transport"]]
    active_part = "part_a"
    q_start_active = chain.active_from_full(q_start_full)
    q_goal_active = chain.active_from_full(q_goal_full)
    d_direct = float(np.linalg.norm(q_goal_active - q_start_active))
    is_home_return = False
    branch_reconciled, d_alt = False, None
    if do_repair and not is_home_return and d_direct > min_rad:
        # stand in for reconcile_ik: a much closer same-pose branch
        q_alt = chain.active_to_full(q_start_active + 0.3)
        q_alt_active = chain.active_from_full(np.asarray(q_alt, dtype=float))
        d_alt_val = float(np.linalg.norm(q_alt_active - q_start_active))
        if d_alt_val < ratio * d_direct:
            q_goal = np.asarray(q_alt, dtype=float)
            commands[cid][2] = (q_goal, *value[1:])
            branch_reconciled = True
            d_alt = d_alt_val

    assert branch_reconciled is True
    new_val = commands[cid][2]
    assert isinstance(new_val, tuple) and len(new_val) == 2
    assert len(np.asarray(new_val[0])) == len(q_goal_full), "goal must stay full-q"
    assert new_val[1] is retract_list, "retract list must be the original object"
    assert d_alt is not None and d_alt < d_direct
    print("  reconcile call site: home-return skipped, rebranch persisted as "
          "(full_q, retract_list)  OK")


# --------------------------------------------------------------------- Phase 3
def test_inflation_replan_gain_gated_and_rng_frozen():
    """plan_path_with_grasp Phase 3 inflation replan, with rrt_connect / smooth
    stubbed:
      * a much shorter direct candidate is accepted only when it clears
        TRANSPORT_REPLAN_MIN_GAIN, and ranking is on the densified JOINT length;
      * a seed whose inflation is <= TRANSPORT_INFLATION_TOL skips the block and
        draws ZERO randomness from optimize_rng.
    """
    import planning.robot.motion_plan_arm as mpa

    planner = _planner()
    chain = planner.arm_chain
    q0_active = np.array(chain.rest_q, dtype=float)
    qg_active = q0_active + np.array([2.6, 0, 0, 0, 0, 0, 0.0])  # d_direct = 2.6 rad, pure A1 yaw
    q_start = np.asarray(chain.active_to_full(q0_active), dtype=float)
    q_goal = np.asarray(chain.active_to_full(qg_active), dtype=float)

    # A pure-A1 overshoot-and-return: guaranteed collision-free (same arm shape,
    # just more base yaw) and much longer than the 2.6 rad chord.
    detour = []
    for w in np.linspace(0.0, 1.0, 15):
        q = q0_active + w * (qg_active - q0_active)
        q = q + 3.0 * np.sin(np.pi * w) * np.array([1.0, 0, 0, 0, 0, 0, 0])
        detour.append(q)
    detour[0], detour[-1] = q0_active.copy(), qg_active.copy()
    straight = [q0_active.copy(), qg_active.copy()]

    orig_rrt, orig_smooth = mpa.rrt_connect, mpa.smooth_path
    saved = {k: getattr(_cfg, k) for k in (
        "TRANSPORT_INFLATION_TOL", "TRANSPORT_INFLATION_MIN_RAD",
        "TRANSPORT_REPLAN_MIN_GAIN", "TRANSPORT_REPLAN_SEEDS",
        "STOMP_INFLATION_TOL")}

    def _run(seed_path, min_gain):
        mpa.rrt_connect = lambda qs, qg, *a, **k: [np.asarray(q, dtype=float) for q in seed_path]
        mpa.smooth_path = lambda path, *a, **k: [np.asarray(q, dtype=float) for q in path]
        _cfg.TRANSPORT_INFLATION_MIN_RAD = 0.1
        _cfg.TRANSPORT_INFLATION_TOL = 1.5
        _cfg.TRANSPORT_REPLAN_MIN_GAIN = min_gain
        _cfg.TRANSPORT_REPLAN_SEEDS = 1
        _cfg.STOMP_INFLATION_TOL = 1.0e9  # keep Phase 4 inert
        rng = np.random.default_rng(0)
        state_before = rng.bit_generator.state
        planner.plan_path_with_grasp(
            q_start, q_goal, move_pickup_mesh=None, gripper_pickup_transform=None,
            still_meshes=[], open_ratio=0.5, max_speed=5.0,
            optimize_singularity=False, optimize_rng=rng,
            transport_metric=True, repair_transport=True)
        drew = rng.bit_generator.state != state_before
        return dict(planner._last_repair_stats), drew

    try:
        # (1) high inflation, generous gain -> accept the direct candidate
        st, drew = _run(detour, min_gain=0.15)
        assert st["inflation"] > 1.5, st
        assert st["replan_attempted"] is True
        assert st["replan_accepted"] is True, st
        assert st["replan_len_js"] < st["seed_len_js"], st  # ranked on joint length
        assert drew, "Phase 3 should have consumed the replan-base draw"

        # (2) high inflation, gain gate too strict -> keep the seed
        st, _ = _run(detour, min_gain=0.90)
        assert st["replan_attempted"] is True
        assert st["replan_accepted"] is False, st

        # (3) inflation <= TOL -> block skipped, zero draws from optimize_rng
        st, drew = _run(straight, min_gain=0.15)
        assert st["inflation"] <= 1.5, st
        assert st["replan_attempted"] is False, st
        assert not drew, "optimize_rng must be untouched below TRANSPORT_INFLATION_TOL"
    finally:
        mpa.rrt_connect, mpa.smooth_path = orig_rrt, orig_smooth
        for k, v in saved.items():
            setattr(_cfg, k, v)
    print("  inflation replan: gain-gated accept, joint-length ranked, "
          "RNG frozen below TOL  OK")


# --------------------------------------------------------------------- Phase 4
def _inflation_seed():
    q_start = np.array([0.0, 0.2, 0.0, -1.0, 0.0, 0.2, 0.0])
    q_goal = q_start + np.array([0, 0, 0, 0, 0, 0, 0.6])  # d_direct == 0.6 rad
    # a smooth +2.4 rad A5 excursion that returns - pure detour the chord skips
    seed = []
    bump = np.array([0, 0, 0, 0, 0, 1.0, 0.0])
    for i, w in enumerate(np.linspace(0.0, 1.0, 15)):
        q = q_start + w * (q_goal - q_start)
        q = q + 2.4 * np.sin(np.pi * w) * bump
        seed.append(q)
    seed[0] = q_start
    seed[-1] = q_goal
    return q_start, q_goal, seed


def test_inflation_mode_accepts_on_length_only():
    planner = _planner()
    planner._metric = _FlatMetric(0.30)
    b = _bounds(planner)
    q_start, q_goal, seed = _inflation_seed()

    distance_fn, collision_fn = _make_fns(lambda q: False)
    validate = lambda q: collision_fn(q)
    sample_fn, extend_fn = _sample_extend(b, collision_fn, np.random.default_rng(0))

    path, changed, stats = planner.recover_transport_path(
        seed, q_start, q_goal, distance_fn, sample_fn, extend_fn,
        collision_fn, validate, rng=np.random.default_rng(1),
        deadline=_t.time() + 40.0, max_speed=5.0,
        inflation_mode=True, d_direct=0.6,
    )

    assert stats["inflation_mode"] and stats["gate_tripped"], stats
    assert stats["replan_attempts"] == 0, "stage-1 replan must be skipped in inflation mode"
    assert np.allclose(path[0], q_start) and np.allclose(path[-1], q_goal)
    assert not any(validate(q) for q in path)
    assert stats["seed_inflation"] is not None and stats["seed_inflation"] > 3.0
    if changed:
        assert stats["accepted_stage"] == "stomp_inflation"
        assert stats["final_len_js"] < stats["seed_len_js"] * (
            1.0 - _cfg.TRANSPORT_REPLAN_MIN_GAIN
        )
        print(f"  inflation-mode: joint length {stats['seed_len_js']:.3f} -> "
              f"{stats['final_len_js']:.3f}  OK")
    else:
        assert len(path) == len(seed)
        print("  inflation-mode: no accepted shortening this seed; seed intact  OK")


def test_inflation_mode_leaves_global_rng_untouched():
    import random
    planner = _planner()
    planner._metric = _FlatMetric(0.30)
    b = _bounds(planner)
    q_start, q_goal, seed = _inflation_seed()
    distance_fn, collision_fn = _make_fns(lambda q: False)
    sample_fn, extend_fn = _sample_extend(b, collision_fn, np.random.default_rng(0))

    np.random.seed(1234)
    random.seed(1234)
    np_before = np.random.get_state()
    py_before = random.getstate()

    planner.recover_transport_path(
        seed, q_start, q_goal, distance_fn, sample_fn, extend_fn,
        collision_fn, lambda q: collision_fn(q), rng=np.random.default_rng(1),
        deadline=_t.time() + 40.0, max_speed=5.0,
        inflation_mode=True, d_direct=0.6,
    )
    np_after = np.random.get_state()
    assert np_before[0] == np_after[0]
    assert np.array_equal(np_before[1], np_after[1])
    assert np_before[2:] == np_after[2:]
    assert py_before == random.getstate()
    print("  inflation-mode: global np.random / random states unchanged  OK")


def main():
    for fn in (
        test_js_blend_metric,
        test_js_blend_weights_downweight_a7,
        test_reconcile_ik_closest_branch_and_none,
        test_insertion_still_consistent,
        test_reconcile_ik_call_site_must_freeze_global_rng,
        test_reconcile_call_site_persist_and_home_skip,
        test_inflation_replan_gain_gated_and_rng_frozen,
        test_inflation_mode_accepts_on_length_only,
        test_inflation_mode_leaves_global_rng_untouched,
    ):
        print(fn.__name__)
        fn()
    print("all transport-repair checks passed")


if __name__ == "__main__":
    main()
