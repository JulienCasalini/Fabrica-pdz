"""Slice a finished dual-arm assembly plan into per-part-insertion segments for
imitation / residual-RL learning.

Given a plan dir (``motion.pkl`` + ``commands.pkl`` + ``grasps.pkl`` produced by
``planning/run_motion_plan.py``) this writes, under ``<log_dir>/imitation_handoff/``:

* ``insertion_index.json``  - the insertion_k <-> part_id map, the pre-insertion
  reset point for every insertion (both arms, both grippers, joint + Cartesian),
  and where each insertion sits in ``motion.pkl`` / ``commands.pkl``.
* ``insertions/insert_<k>_part_<pid>.npz`` - per insertion: the nominal insertion
  trajectory the residual policy superimposes on, the nominal approach
  (transport) trajectory that leads into it, the reset joint vectors, the goal
  joint vector, and the static holder-arm configuration to hold during the
  insertion.
* ``nominal_plan.json`` / ``nominal_plan.npz`` - the complete nominal plan
  (every segment, both arms, active-joint space) so the learner has the full
  reference trajectory, not just the insertion windows.
* ``robot_meta.json`` - arm base placements, joint limits, rest pose, EE frame,
  control/speed metadata, gripper-command semantics.
* ``README.md`` - how the other agent consumes all of the above.

``motion.pkl`` schema (one row per segment)::

    [actor, kind, payload, active_part, task]
    actor : 'move'  -> the inserting arm (real_robot: robot_right / robot_num 2)
            'hold'  -> the holder arm    (real_robot: robot_left  / robot_num 1)
    kind  : 'arm'   -> payload is a list of 7-vectors (active joint waypoints)
            'gripper' -> payload is a scalar gripper command
    task  : 'init' | 'transport' | 'switch' | 'assembly' | 'open' | 'close'
            'assembly' + actor 'move' == a straight-line part insertion.

Run inside the ``fabrica-kuka-pdz8`` conda env (needs the arm chain for FK).
"""

import argparse
import json
import os
import pickle
import sys

import numpy as np

project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from planning.robot.util_arm import get_arm_chain  # noqa: E402

# assembly-task Cartesian speed cap from planning/run_motion_plan.py `max_speed`.
ASSEMBLY_MAX_SPEED_CM_S = 0.3
TRANSPORT_MAX_SPEED_CM_S = 4.0
# real_robot/run.py streams non-insertion waypoints at this fixed period.
DEFAULT_STREAM_DT_S = 0.1


def _fk_pose_m(chain, q_active):
    """4x4 EE pose in metres for a 7-vector of active joint angles."""
    full = chain.active_to_full(np.asarray(q_active, dtype=float))
    T = np.array(chain.forward_kinematics(full), dtype=float)
    T[:3, 3] /= 100.0  # chain runs in cm
    return T


def _as_arm_array(payload):
    return np.asarray(payload, dtype=float).reshape(len(payload), -1)


def slice_plan(assembly_dir, log_dir):
    with open(os.path.join(log_dir, "motion.pkl"), "rb") as fp:
        motion = pickle.load(fp)
    with open(os.path.join(log_dir, "commands.pkl"), "rb") as fp:
        commands = pickle.load(fp)
    with open(os.path.join(log_dir, "grasps.pkl"), "rb") as fp:
        grasps = pickle.load(fp)

    arm_type = grasps["arm"]
    gripper_type = grasps["gripper"]
    chains = {
        "move": get_arm_chain(arm_type, motion_type="move"),
        "hold": get_arm_chain(arm_type, motion_type="hold"),
    }
    n_active = int(np.asarray(chains["move"].get_active_link_bounds()).shape[0])

    part_ids = sorted(
        f[:-4] for f in os.listdir(assembly_dir) if f.endswith(".obj")
    )

    # ---- walk the plan, tracking both arms' joint state and gripper value ----
    state = {
        "move": {"arm": None, "gripper": None},
        "hold": {"arm": None, "gripper": None},
    }
    # index of the most recent 'move'+'arm'+'transport' segment per active_part
    last_move_transport_for_part = {}
    segment_records = []  # lightweight description of every segment
    insertions = []

    for si, seg in enumerate(motion):
        actor, kind, payload, active_part, task = seg
        rec = {
            "segment_index": si,
            "actor": actor,
            "kind": kind,
            "task": task,
            "active_part": active_part,
        }
        if kind == "arm":
            arr = _as_arm_array(payload)
            rec["n_waypoints"] = int(arr.shape[0])
            rec["dof"] = int(arr.shape[1])
        else:
            rec["gripper_command"] = float(payload)
        segment_records.append(rec)

        if kind == "arm":
            arr = _as_arm_array(payload)
            if actor == "move" and task == "transport":
                last_move_transport_for_part[active_part] = si

            if actor == "move" and task == "assembly":
                k = len(insertions)
                q_reset_move = arr[0].copy()
                q_goal_move = arr[-1].copy()
                q_hold = (
                    np.asarray(state["hold"]["arm"], dtype=float).copy()
                    if state["hold"]["arm"] is not None
                    else None
                )
                approach_si = last_move_transport_for_part.get(active_part)
                approach = (
                    _as_arm_array(motion[approach_si][2])
                    if approach_si is not None
                    else None
                )
                insertions.append(
                    {
                        "insertion_index": k,
                        "part_id": active_part,
                        "segment_index": si,
                        "approach_segment_index": approach_si,
                        "n_insertion_waypoints": int(arr.shape[0]),
                        "insertion_joint_travel_l1_rad": float(
                            np.abs(np.diff(arr, axis=0)).sum()
                        ),
                        "reset_point": {
                            "move_arm_q": q_reset_move.tolist(),
                            "hold_arm_q": None if q_hold is None else q_hold.tolist(),
                            "move_gripper_command": state["move"]["gripper"],
                            "hold_gripper_command": state["hold"]["gripper"],
                            "move_ee_pose_m": _fk_pose_m(
                                chains["move"], q_reset_move
                            ).tolist(),
                            "hold_ee_pose_m": None
                            if q_hold is None
                            else _fk_pose_m(chains["hold"], q_hold).tolist(),
                        },
                        "insertion_goal": {
                            "move_arm_q": q_goal_move.tolist(),
                            "move_ee_pose_m": _fk_pose_m(
                                chains["move"], q_goal_move
                            ).tolist(),
                        },
                        "_arrays": {
                            "nominal_insertion_traj_move": arr.copy(),
                            "nominal_approach_traj_move": approach,
                            "reset_move_arm_q": q_reset_move,
                            "reset_hold_arm_q": q_hold,
                            "goal_move_arm_q": q_goal_move,
                        },
                    }
                )
            # update state after processing
            state[actor]["arm"] = arr[-1].copy()
        else:  # gripper
            state[actor]["gripper"] = float(payload)

    inserted_parts = [ins["part_id"] for ins in insertions]
    holder_parts = [p for p in part_ids if p not in inserted_parts]

    meta = {
        "assembly": os.path.basename(os.path.normpath(assembly_dir)),
        "assembly_dir": assembly_dir,
        "log_dir": log_dir,
        "arm_type": arm_type,
        "gripper_type": gripper_type,
        "n_active_joints": n_active,
        "part_ids": part_ids,
        "inserted_parts_in_order": inserted_parts,
        "holder_part_ids": holder_parts,
        "n_insertions": len(insertions),
        "n_motion_segments": len(motion),
        "n_commands": len(commands),
        "actor_role": {
            "move": "inserting arm (real_robot robot_right / robot_num 2)",
            "hold": "holder arm (real_robot robot_left / robot_num 1)",
        },
        "assembly_max_speed_cm_s": ASSEMBLY_MAX_SPEED_CM_S,
        "transport_max_speed_cm_s": TRANSPORT_MAX_SPEED_CM_S,
        "stream_dt_s_non_insertion": DEFAULT_STREAM_DT_S,
    }

    robot_meta = {
        "arm_type": arm_type,
        "n_active_joints": n_active,
        "joint_order": "URDF joint order lbr_A1..lbr_A7 (same as motion.pkl rows)",
        "arms": {
            role: {
                "base_pos_cm": np.asarray(chains[role].base_pos).tolist(),
                "base_euler_rpy_rad": np.asarray(chains[role].base_euler).tolist(),
                "rest_q_rad": list(chains[role].rest_q),
                "active_joint_bounds_rad": np.asarray(
                    chains[role].get_active_link_bounds()
                ).tolist(),
            }
            for role in ("move", "hold")
        },
        "ee_frame": "child link of lbr_joint_ee; poses reported metres, +Z out of the flange",
        "fk_units": "planning chain runs in cm (scale_translation=100); handoff arrays already converted to m",
        "gripper_command_semantics": (
            "the scalar in a ['*','gripper',v,*,task] row / *_gripper_command field is "
            "passed straight to real_robot RobotInterface.goto_gripper(v). For a 'close' "
            "task real_robot/run.py sends v - 1/8 with grasp=True; 'open'/'init' send v as-is."
        ),
        "assembly_max_speed_cm_s": ASSEMBLY_MAX_SPEED_CM_S,
        "transport_max_speed_cm_s": TRANSPORT_MAX_SPEED_CM_S,
        "stream_dt_s_non_insertion": DEFAULT_STREAM_DT_S,
    }

    return {
        "meta": meta,
        "robot_meta": robot_meta,
        "segments": segment_records,
        "insertions": insertions,
        "motion": motion,
        "commands": commands,
        "chains": chains,
    }


def write_handoff(assembly_dir, log_dir, out_dir=None):
    sliced = slice_plan(assembly_dir, log_dir)
    out_dir = out_dir or os.path.join(log_dir, "imitation_handoff")
    ins_dir = os.path.join(out_dir, "insertions")
    os.makedirs(ins_dir, exist_ok=True)

    meta = sliced["meta"]
    insertions = sliced["insertions"]

    # ---- per-insertion npz + json summary ----
    index_entries = []
    for ins in insertions:
        arrs = ins.pop("_arrays")
        k, pid = ins["insertion_index"], ins["part_id"]
        npz_name = f"insert_{k}_part_{pid}.npz"
        npz_payload = {
            "nominal_insertion_traj_move": arrs["nominal_insertion_traj_move"],
            "reset_move_arm_q": arrs["reset_move_arm_q"],
            "goal_move_arm_q": arrs["goal_move_arm_q"],
        }
        if arrs["nominal_approach_traj_move"] is not None:
            npz_payload["nominal_approach_traj_move"] = arrs["nominal_approach_traj_move"]
        if arrs["reset_hold_arm_q"] is not None:
            npz_payload["reset_hold_arm_q"] = arrs["reset_hold_arm_q"]
        np.savez(os.path.join(ins_dir, npz_name), **npz_payload)
        entry = dict(ins)
        entry["npz"] = os.path.join("insertions", npz_name)
        index_entries.append(entry)

    index = {
        "meta": meta,
        "insertion_to_part": {
            str(ins["insertion_index"]): ins["part_id"] for ins in insertions
        },
        "reset_protocol": (
            "After each training episode for insertion k: command the move arm to "
            "reset_point.move_arm_q and the hold arm to reset_point.hold_arm_q "
            "(both 7-vectors, rad), set the grippers to *_gripper_command, then hand "
            "control to the residual policy whose feed-forward is "
            "nominal_insertion_traj_move and whose target is insertion_goal.move_arm_q."
        ),
        "insertions": index_entries,
    }
    with open(os.path.join(out_dir, "insertion_index.json"), "w") as fp:
        json.dump(index, fp, indent=2)

    # ---- full nominal plan ----
    nominal_json = {"meta": meta, "segments": []}
    npz_traj = {}
    for rec, seg in zip(sliced["segments"], sliced["motion"]):
        actor, kind, payload, active_part, task = seg
        item = dict(rec)
        if kind == "arm":
            arr = _as_arm_array(payload)
            key = f"seg{rec['segment_index']:03d}_{actor}_{task}"
            npz_traj[key] = arr
            item["traj_key"] = key
            item["traj_shape"] = list(arr.shape)
        else:
            item["gripper_command"] = float(payload)
        nominal_json["segments"].append(item)
    with open(os.path.join(out_dir, "nominal_plan.json"), "w") as fp:
        json.dump(nominal_json, fp, indent=2)
    np.savez(os.path.join(out_dir, "nominal_plan.npz"), **npz_traj)

    with open(os.path.join(out_dir, "robot_meta.json"), "w") as fp:
        json.dump(sliced["robot_meta"], fp, indent=2)

    _write_readme(out_dir, meta, index_entries)

    print(f"[export_insertion_handoff] {meta['assembly']}: "
          f"{meta['n_insertions']} insertions -> {out_dir}")
    for e in index_entries:
        print(f"  insertion {e['insertion_index']}: part {e['part_id']}  "
              f"seg {e['segment_index']} (approach seg {e['approach_segment_index']})  "
              f"{e['n_insertion_waypoints']} wp")
    return out_dir


def _write_readme(out_dir, meta, index_entries):
    lines = []
    lines.append(f"# Insertion handoff - {meta['assembly']}")
    lines.append("")
    lines.append(f"Plan dir: `{meta['log_dir']}`")
    lines.append(f"Assembly: `{meta['assembly_dir']}`  |  arm: `{meta['arm_type']}`  |  "
                 f"gripper: `{meta['gripper_type']}`  |  {meta['n_active_joints']} joints/arm")
    lines.append("")
    lines.append("## Roles")
    lines.append("")
    lines.append("| plan actor | arm | real_robot | during an insertion |")
    lines.append("|---|---|---|---|")
    lines.append(f"| `move` | inserting arm | `robot_right` / `robot_num 2` (residual arm) | executes the insertion |")
    lines.append(f"| `hold` | holder arm | `robot_left` / `robot_num 1` | holds the base part static |")
    lines.append("")
    lines.append(f"Holder part(s): `{meta['holder_part_ids']}` (never inserted, held by the `hold` arm).")
    lines.append(f"Inserted parts, in plan order: `{meta['inserted_parts_in_order']}`.")
    lines.append("")
    lines.append("## Insertion <-> part map")
    lines.append("")
    lines.append("| insertion k | part_id | motion.pkl seg | approach (transport) seg | insertion waypoints |")
    lines.append("|---|---|---|---|---|")
    for e in index_entries:
        lines.append(f"| {e['insertion_index']} | {e['part_id']} | {e['segment_index']} | "
                     f"{e['approach_segment_index']} | {e['n_insertion_waypoints']} |")
    lines.append("")
    lines.append("## Files")
    lines.append("")
    lines.append("* `insertion_index.json` - everything below in one JSON: the k<->part map, "
                 "the reset point for every insertion (both arms, both grippers, joint + 4x4 EE pose in m), "
                 "and the `motion.pkl` / `commands.pkl` indices.")
    lines.append("* `insertions/insert_<k>_part_<pid>.npz` - per insertion:")
    lines.append("  * `nominal_insertion_traj_move` `(N,7)` - the insertion joint trajectory the "
                 "**residual policy superimposes its actions on**. Last row == goal.")
    lines.append("  * `nominal_approach_traj_move` `(M,7)` - the free-space transport that leads into the "
                 "insertion (ends exactly at `reset_move_arm_q`). Context / warm-start, not part of the residual window.")
    lines.append("  * `reset_move_arm_q` `(7,)` - **pre-insertion reset pose** for the inserting arm.")
    lines.append("  * `reset_hold_arm_q` `(7,)` - static holder-arm pose to command before every episode.")
    lines.append("  * `goal_move_arm_q` `(7,)` - insertion target joint vector.")
    lines.append("* `nominal_plan.json` + `nominal_plan.npz` - the complete nominal plan, every segment, "
                 "both arms, active-joint space (`segNNN_<actor>_<task>` keys in the npz).")
    lines.append("* `robot_meta.json` - arm base placements, joint limits, rest pose, EE frame, speeds, "
                 "gripper-command semantics.")
    lines.append("")
    lines.append("## Reset / rollout protocol")
    lines.append("")
    lines.append("For insertion `k` (episode loop):")
    lines.append("")
    lines.append("1. Command `hold` arm -> `reset_hold_arm_q`; set `hold`/`move` grippers to the "
                 "`*_gripper_command` values in `insertion_index.json`.")
    lines.append("2. Command `move` arm -> `reset_move_arm_q` (this is the reset point).")
    lines.append("3. Residual policy runs: action = pi(obs) superimposed on `nominal_insertion_traj_move`, "
                 "target `goal_move_arm_q`. (Matches `real_robot/run.py` `execute_rl_policy` / "
                 "`execute_openloop_policy` with `goal_joints=d[i][2][-1]`.)")
    lines.append("4. On episode end, go back to step 1.")
    lines.append("")
    lines.append("## Notes")
    lines.append("")
    lines.append(f"* Insertion segments move at <= {meta['assembly_max_speed_cm_s']} cm/s (straight-line, "
                 "Cartesian-speed-limited); transport/switch at "
                 f"{meta['transport_max_speed_cm_s']} cm/s. Non-insertion waypoints stream at "
                 f"{meta['stream_dt_s_non_insertion']} s each in `real_robot/run.py`.")
    lines.append("* Joint vectors are radians, URDF order `lbr_A1..lbr_A7`, already in the plan's "
                 "active-joint space (no base DOF).")
    lines.append("* Per-frame part + gripper poses for the whole replay are in the sibling `traj.npy` "
                 "(allow-pickle) if the policy needs object poses.")
    lines.append("* This bundle is regenerated by `python planning/export_insertion_handoff.py "
                 f"--assembly-dir {meta['assembly_dir']} --log-dir {meta['log_dir']}`.")
    lines.append("")
    with open(os.path.join(out_dir, "README.md"), "w") as fp:
        fp.write("\n".join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--assembly-dir", required=True)
    ap.add_argument("--log-dir", required=True)
    ap.add_argument("--out-dir", default=None,
                    help="default: <log-dir>/imitation_handoff")
    args = ap.parse_args()
    write_handoff(args.assembly_dir, args.log_dir, args.out_dir)


if __name__ == "__main__":
    main()
