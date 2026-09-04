"""H1 / T5.R1: FK of fabrica_kuka.urdf vs planning chain FK for shipped KUKA grasps.

Position + fingertip-offset half (pdz_hand, raw chain FK) was already green.
This adds the orientation half: get_gripper_pos_quat_from_arm_q applies a
basis-direction remap (constant flange->gripper mounting offset) on top of the
raw flange rotation; that remapped frame is what should match the URDF's
pdz_fingertip_centered orientation (approach = -Z, opening axis = +X, per
get_pdz_basis_directions).

Run in fabrica-kuka-pdz8, from /home/pdzuser/Fabrica-pdz:
    python <this file>
"""
import os, sys, itertools, pickle
import numpy as np
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, "/home/pdzuser/Fabrica-pdz")
os.chdir("/home/pdzuser/Fabrica-pdz")

from planning.robot.util_arm import get_arm_chain, get_gripper_pos_quat_from_arm_q

URDF = "/home/pdzuser/Fabrica-pdz/learning/assets/fabrica/urdf/fabrica_kuka.urdf"
GRASPS_PKL = "logs/kuka_pdz8_cm_isaac/plumbers_block/grasps.pkl"
N_GRASPS = 12
POS_TOL_M = 1e-3
ROT_TOL_DEG = 1.0


def rpy_xyz(origin):
    if origin is None:
        return np.eye(3), np.zeros(3)
    rpy = np.array([float(x) for x in (origin.get("rpy") or "0 0 0").split()])
    xyz = np.array([float(x) for x in (origin.get("xyz") or "0 0 0").split()])
    return R.from_euler("xyz", rpy).as_matrix(), xyz


def T(Rm, p):
    M = np.eye(4)
    M[:3, :3] = Rm
    M[:3, 3] = p
    return M


def urdf_fk(urdf_path, joint_values, target_link, base_T=np.eye(4)):
    root = ET.parse(urdf_path).getroot()
    joints, children = {}, {}
    for j in root.findall("joint"):
        nm = j.get("name")
        jd = dict(
            type=j.get("type"),
            parent=j.find("parent").get("link"),
            child=j.find("child").get("link"),
            origin=j.find("origin"),
            axis=j.find("axis"),
        )
        joints[nm] = jd
        children[jd["child"]] = nm
    chain = []
    link = target_link
    while link in children:
        jn = children[link]
        chain.append(jn)
        link = joints[jn]["parent"]
    chain.reverse()
    M = base_T.copy()
    for jn in chain:
        jd = joints[jn]
        Rm, xyz = rpy_xyz(jd["origin"])
        M = M @ T(Rm, xyz)
        q = joint_values.get(jn, 0.0)
        if jd["type"] == "revolute":
            ax = np.array([float(x) for x in jd["axis"].get("xyz").split()])
            M = M @ T(R.from_rotvec(ax / np.linalg.norm(ax) * q).as_matrix(), np.zeros(3))
        elif jd["type"] == "prismatic":
            ax = np.array([float(x) for x in jd["axis"].get("xyz").split()])
            M = M @ T(np.eye(3), ax / np.linalg.norm(ax) * q)
    return M


def quat_angle_deg(q1, q2):
    """q1, q2 in [w,x,y,z]; angle between rotations, robust to the q/-q sign ambiguity."""
    dot = np.clip(abs(np.dot(q1, q2)), -1.0, 1.0)
    return np.degrees(2 * np.arccos(dot))


d = pickle.load(open(GRASPS_PKL, "rb"))
g = d["grasps"]["0"]["move"]
flat = list(itertools.chain.from_iterable(g)) if isinstance(g[0], list) else g

chain = get_arm_chain("kuka", motion_type="move")
base_pos_cm = np.array(chain.links[0].origin_translation, dtype=float)
base_euler = np.array(chain.links[0].origin_orientation, dtype=float)
base_T_m = T(R.from_euler("xyz", base_euler).as_matrix(), base_pos_cm / 100.0)

worst_pos_hand = worst_rot_hand = 0.0
worst_pos_tip = worst_rot_tip = 0.0

n = min(N_GRASPS, len(flat))
for idx, gr in enumerate(flat[:n]):
    arm_q_full = np.asarray(gr.arm_q, dtype=float)  # [pad, A1..A7, pad]
    A = arm_q_full[1:8]

    # --- position + raw-flange-rotation half (pdz_hand), previously validated ---
    Tc = chain.forward_kinematics(arm_q_full)
    plan_pos_m = Tc[:3, 3] / 100.0
    plan_rot = Tc[:3, :3]

    jv = {f"lbr_A{i + 1}": A[i] for i in range(7)}
    open_ratio = min(max(gr.open_ratio, 0.0), 1.0)
    jv["pdz_left_finger"] = 0.032 * open_ratio
    jv["pdz_right_finger"] = 0.032 * open_ratio
    Mh = urdf_fk(URDF, jv, "pdz_hand", base_T_m)
    dp = np.linalg.norm(Mh[:3, 3] - plan_pos_m)
    dr = np.degrees(np.arccos(np.clip((np.trace(plan_rot.T @ Mh[:3, :3]) - 1) / 2, -1, 1)))
    worst_pos_hand = max(worst_pos_hand, dp)
    worst_rot_hand = max(worst_rot_hand, dr)

    # --- orientation half: get_gripper_pos_quat_from_arm_q vs pdz_fingertip_centered ---
    # pos_p is the flange/pdz_hand position (get_gripper_pos_quat_from_arm_q applies no
    # offset without has_ft_sensor=True); quat_p is the remapped "gripper convention"
    # orientation, which is what pdz_fingertip_centered's *rotation* (not position -- the
    # fingertip is a separate physical point 0.1485 m out) must match.
    pos_p, quat_p = get_gripper_pos_quat_from_arm_q(chain, arm_q_full, "pdz")  # quat_p = [w,x,y,z], pos_p in cm
    Mf = urdf_fk(URDF, jv, "pdz_fingertip_centered", base_T_m)
    quat_f = R.from_matrix(Mf[:3, :3]).as_quat()[[3, 0, 1, 2]]  # [w,x,y,z]

    dp_tip = np.linalg.norm(pos_p / 100.0 - Mh[:3, 3])  # pos_p vs pdz_hand (same physical point)
    dr_tip = quat_angle_deg(quat_p, quat_f)              # quat_p vs pdz_fingertip_centered rotation
    worst_pos_tip = max(worst_pos_tip, dp_tip)
    worst_rot_tip = max(worst_rot_tip, dr_tip)

    if idx < 5:
        approach = Mh[:3, :3] @ np.array([0, 0, 1.0])
        tip_off = Mf[:3, 3] - Mh[:3, 3]
        print(f"grasp {idx}: pdz_hand  |pos err|={dp * 1000:.4f} mm  rot err={dr:.4f} deg")
        print(f"           fingertip offset (m)={tip_off.round(5)}  |={np.linalg.norm(tip_off):.4f}  along approach={approach @ tip_off:.4f}")
        print(f"           gripper-conv (pos_p vs pdz_hand, quat_p vs fingertip rot) |pos err|={dp_tip * 1000:.4f} mm  quat err={dr_tip:.4f} deg")
        print(f"           quat_p (planning, w,x,y,z)={quat_p.round(5)}  quat_f (urdf fingertip)={quat_f.round(5)}")

print()
print(f"WORST over {n} grasps -- pdz_hand:            pos {worst_pos_hand * 1000:.4f} mm, rot {worst_rot_hand:.4f} deg")
print(f"WORST over {n} grasps -- gripper convention:    pos {worst_pos_tip * 1000:.4f} mm, rot {worst_rot_tip:.4f} deg")
passed = (worst_pos_hand < POS_TOL_M and worst_rot_hand < ROT_TOL_DEG
          and worst_pos_tip < POS_TOL_M and worst_rot_tip < ROT_TOL_DEG)
print("PASS" if passed else "FAIL")
