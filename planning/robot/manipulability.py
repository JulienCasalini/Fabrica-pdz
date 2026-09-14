"""Pinocchio-backed manipulability / conditioning metric for a single arm.

Used by the STOMP transport-trajectory singularity recovery
(`planning/robot/motion_plan_arm.py::recover_transport_path`) to (a) gate which
transport segments are near-singular and (b) score how far a configuration sits
from an arm singularity. Kinematics/Jacobian only - no geometry model is built,
so this never participates in collision checking (that stays on the existing
trimesh / python-fcl `collision_fn`).

State vector convention: the N active joint angles in URDF joint order
(`lbr_A1..lbr_A7` for the KUKA), i.e. exactly `arm_chain.active_from_full` /
`arm_chain.active_to_full`. For the KUKA the pinocchio model has nq == 7 and q
maps 1:1 to the active vector.

Do NOT source `/opt/ros/humble` before importing this module; it shadows the
env's numpy/scipy and the cmeel `pin` wheel.
"""

import os

import numpy as np

try:  # pinocchio is an optional dependency; callers guard on IMPORT_ERROR
    import pinocchio as pin

    IMPORT_ERROR = None
except Exception as exc:  # pragma: no cover - only hit when pin is missing
    pin = None
    IMPORT_ERROR = exc

_PROJECT_BASE_DIR = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
)

# Default Jacobian translational-row scaling (metres). Divides the three
# translational rows so translational (m/rad) and rotational (rad/rad)
# sensitivities are comparable before the SVD. Kept in config as
# STOMP_CHAR_LENGTH_M; imported lazily to avoid a hard config dependency here.
try:
    from planning.config import STOMP_CHAR_LENGTH_M as _DEFAULT_CHAR_LENGTH_M
except Exception:  # pragma: no cover
    _DEFAULT_CHAR_LENGTH_M = 0.5

# Per-arm URDF (relative to the project root) and the end-effector frame whose
# Jacobian we score. The KUKA frame is the child link of the fixed `lbr_joint_ee`
# joint; it matches the terminal frame of the ikpy chain FK (verified by
# `_verify_against_chain`).
_ARM_URDF = {
    "kuka": "assets/kuka/kuka.urdf",
}
_ARM_EE_FRAME = {
    "kuka": "lbr_link_ee",
}

# `_verify_against_chain` is expensive (it builds an ikpy chain); run it once per
# arm type per process.
_VERIFIED = set()

_FK_PARITY_TOL_M = 1e-6


class ManipulabilityMetric:
    """Thin pinocchio wrapper - one instance per arm (move / hold).

    Parameters
    ----------
    arm_type : str
        Currently only ``'kuka'`` is supported; other arms raise
        ``NotImplementedError`` so callers can degrade to "optimization
        disabled" rather than silently mis-scoring.
    char_length_m : float
        Translational-row scaling for the Jacobian (metres).
    verify : bool
        Run the ikpy FK-parity self-check on first construction for this arm
        type (default True).
    """

    def __init__(self, arm_type, char_length_m=_DEFAULT_CHAR_LENGTH_M, verify=True):
        if IMPORT_ERROR is not None:
            raise ImportError(
                f"pinocchio (pip `pin`) is not importable: {IMPORT_ERROR!r}"
            )
        if arm_type not in _ARM_URDF:
            raise NotImplementedError(
                f"ManipulabilityMetric has no frame map for arm_type={arm_type!r}"
            )
        self.arm_type = arm_type
        self.char_length_m = float(char_length_m)

        urdf_path = os.path.join(_PROJECT_BASE_DIR, _ARM_URDF[arm_type])
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        frame_name = _ARM_EE_FRAME[arm_type]
        if not self.model.existFrame(frame_name):
            raise RuntimeError(
                f"EE frame {frame_name!r} missing from {urdf_path}; "
                f"frames = {[f.name for f in self.model.frames]}"
            )
        self.frame_id = self.model.getFrameId(frame_name)
        self.n = self.model.nq

        if verify and arm_type not in _VERIFIED:
            self._verify_against_chain()
            _VERIFIED.add(arm_type)

    # ------------------------------------------------------------------ core
    def _q(self, q_active):
        q = np.asarray(q_active, dtype=float).reshape(-1)
        if q.shape[0] != self.n:
            raise ValueError(
                f"expected {self.n} active joint angles, got {q.shape[0]}"
            )
        return q

    def ee_translation(self, q_active):
        """End-effector translation (metres) in the URDF root frame."""
        q = self._q(q_active)
        pin.framesForwardKinematics(self.model, self.data, q)
        return np.asarray(self.data.oMf[self.frame_id].translation).copy()

    def jacobian(self, q_active):
        """6x7 end-effector frame Jacobian, LOCAL_WORLD_ALIGNED (unscaled).

        Rows 0-2 translational (m/rad), rows 3-5 rotational (rad/rad).
        """
        q = self._q(q_active)
        J = pin.computeFrameJacobian(
            self.model, self.data, q, self.frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        return np.asarray(J).copy()

    def scaled_jacobian(self, q_active):
        """`jacobian` with the translational rows divided by ``char_length_m``.

        Singular values of this matrix are invariant to a constant base
        rotation, so the workcell base placement need not be applied.
        """
        J = self.jacobian(q_active)
        J[:3, :] /= self.char_length_m
        return J

    def singular_values(self, q_active):
        return np.linalg.svd(self.scaled_jacobian(q_active), compute_uv=False)

    def sigma_min(self, q_active):
        """Smallest singular value of the scaled 6x7 Jacobian."""
        return float(self.singular_values(q_active)[-1])

    def sigma_max(self, q_active):
        return float(self.singular_values(q_active)[0])

    def inv_condition(self, q_active):
        """``sigma_min / sigma_max`` in (0, 1]; 0 at a singularity."""
        sv = self.singular_values(q_active)
        smax = float(sv[0])
        if smax <= 0.0:
            return 0.0
        return float(sv[-1] / smax)

    def yoshikawa(self, q_active):
        """``sqrt(det(J J^T))`` on the scaled Jacobian - diagnostic only."""
        J = self.scaled_jacobian(q_active)
        det = np.linalg.det(J @ J.T)
        return float(np.sqrt(max(det, 0.0)))

    # ------------------------------------------------------------- batch helpers
    def sigma_min_path(self, path_active):
        """`sigma_min` for every row of an (M, n) active-joint path -> (M,)."""
        return np.array([self.sigma_min(q) for q in np.asarray(path_active)])

    def inv_condition_path(self, path_active):
        return np.array([self.inv_condition(q) for q in np.asarray(path_active)])

    # ------------------------------------------------------------------- checks
    def _verify_against_chain(self):
        """Assert pinocchio FK translation matches the ikpy chain FK.

        Catches a wrong frame id or joint-order mismatch loudly at construction
        time. The ikpy chain runs in centimetres with ``scale_translation=100``;
        it is built at an identity base so the comparison is frame-consistent
        with pinocchio's URDF-root Jacobian.
        """
        from planning.robot.util_arm import get_arm_chain

        chain = get_arm_chain(
            self.arm_type, base_pos=[0.0, 0.0, 0.0], base_euler=[0.0, 0.0, 0.0]
        )
        bounds = [
            link.bounds for link in chain.links if link.joint_type != "fixed"
        ]
        rng = np.random.default_rng(0)
        max_err = 0.0
        for _ in range(20):
            q = np.array(
                [rng.uniform(lo, hi) for (lo, hi) in bounds], dtype=float
            )
            p_pin = self.ee_translation(q)
            p_chain = chain.forward_kinematics(chain.active_to_full(q))[:3, 3] / 100.0
            max_err = max(max_err, float(np.linalg.norm(p_pin - p_chain)))
        assert max_err < _FK_PARITY_TOL_M, (
            f"ManipulabilityMetric FK parity failed for {self.arm_type}: "
            f"max translation error {max_err:.3e} m >= {_FK_PARITY_TOL_M:.0e} m "
            f"(wrong EE frame or joint order?)"
        )


def try_build_metric(arm_type, char_length_m=_DEFAULT_CHAR_LENGTH_M, verbose=False):
    """Best-effort constructor: returns a `ManipulabilityMetric` or ``None``.

    Used by `ArmMotionPlanner.__init__` so a missing pinocchio import or a
    non-KUKA arm degrades to "singularity optimization disabled" instead of
    crashing the planner.
    """
    try:
        return ManipulabilityMetric(arm_type, char_length_m=char_length_m)
    except (ImportError, NotImplementedError, RuntimeError, AssertionError) as exc:
        if verbose:
            print(f"[manipulability] disabled for arm_type={arm_type!r}: {exc}")
        return None
