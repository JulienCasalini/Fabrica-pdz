"""Preflight and optionally revalidate the shipped KUKA + PDZ8 plans."""

import argparse
import importlib
import json
import os
import pickle
import platform
import sys

import numpy as np


PROJECT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, PROJECT_DIR)

ASSEMBLIES = ("plumbers_block", "cooling_manifold")
REQUIRED_MODULES = (
    "fcl",
    "ikpy",
    "manifold3d",
    "networkx",
    "numpy",
    "redmax_py",
    "scipy",
    "trimesh",
)
REQUIRED_PATHS = (
    "simulation/externals/libigl/CMakeLists.txt",
    "simulation/externals/pybind11/CMakeLists.txt",
    "assets/kuka/kuka.urdf",
    "assets/pdz/collision/base.obj",
    "assets/pdz/collision/d405.obj",
    "assets/pdz/collision/finger_left.obj",
    "assets/pdz/collision/finger_right.obj",
)


def require(condition, message, failures):
    label = "OK" if condition else "FAIL"
    print(f"[{label}] {message}")
    if not condition:
        failures.append(message)


def check(log_root, deep):
    failures = []
    require(platform.system() == "Linux", "Linux host", failures)
    require(
        sys.version_info[:2] == (3, 10),
        f"Python 3.10 (running {platform.python_version()})",
        failures,
    )

    for module_name in REQUIRED_MODULES:
        try:
            module = importlib.import_module(module_name)
            version = getattr(module, "__version__", "available")
            require(True, f"import {module_name} ({version})", failures)
        except Exception as exc:
            require(False, f"import {module_name}: {exc}", failures)

    for relative_path in REQUIRED_PATHS:
        require(
            os.path.isfile(os.path.join(PROJECT_DIR, relative_path)),
            relative_path,
            failures,
        )

    from planning.robot.geometry import get_pdz_pad_gap_closed, get_pdz_pad_thickness
    from planning.robot.workcell import get_table_bounds

    lower, upper = get_table_bounds("kuka")
    require(
        list(lower) == [-55.5, -87.7] and list(upper) == [55.5, 27.3],
        f"table bounds {lower.tolist()} to {upper.tolist()} cm",
        failures,
    )
    require(
        np.isclose(get_pdz_pad_thickness("pdz"), 0.8)
        and np.isclose(get_pdz_pad_gap_closed("pdz"), 1.2),
        "full PDZ model uses 8 mm pads and a 12 mm closed gap",
        failures,
    )

    for assembly in ASSEMBLIES:
        assembly_dir = os.path.join(PROJECT_DIR, "assets", "fabrica", assembly)
        plan_dir = os.path.join(log_root, assembly)
        source_cache = os.path.join(
            PROJECT_DIR,
            "planning",
            "reference_grasps",
            "kuka_pdz14",
            assembly,
            "grasps.pkl",
        )
        for required in (
            os.path.join(assembly_dir, "0.obj"),
            source_cache,
            os.path.join(plan_dir, "precedence.pkl"),
            os.path.join(plan_dir, "grasps.pkl"),
            os.path.join(plan_dir, "tree_opt.pkl"),
            os.path.join(plan_dir, "fixture", "fixture.obj"),
            os.path.join(plan_dir, "fixture", "pickup.json"),
            os.path.join(plan_dir, "motion.pkl"),
            os.path.join(plan_dir, "validation.json"),
        ):
            require(os.path.isfile(required), os.path.relpath(required, PROJECT_DIR), failures)

        grasp_path = os.path.join(plan_dir, "grasps.pkl")
        validation_path = os.path.join(plan_dir, "validation.json")
        if os.path.isfile(grasp_path):
            with open(grasp_path, "rb") as fp:
                grasps = pickle.load(fp)
            require(
                grasps.get("arm") == "kuka" and grasps.get("gripper") == "pdz",
                f"{assembly}: arm=kuka, gripper=pdz",
                failures,
            )
        if os.path.isfile(validation_path):
            with open(validation_path, "r") as fp:
                saved = json.load(fp)
            require(
                saved.get("success") is True and saved.get("all_parts_final") is True,
                f"{assembly}: shipped validation passes",
                failures,
            )

        if deep and not failures:
            from planning.validate_assembly_motion import validate

            report = validate(assembly_dir, plan_dir)
            require(
                report["success"],
                f"{assembly}: fresh dense validation passes",
                failures,
            )

    if failures:
        print(f"\nPreflight failed with {len(failures)} problem(s).")
        return 1
    print("\nKUKA + full PDZ 8 mm reproduction preflight passed.")
    return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--log-root",
        default=os.path.join(PROJECT_DIR, "logs", "kuka_pdz8_table111x115"),
    )
    parser.add_argument(
        "--deep",
        action="store_true",
        help="replay every insertion sample instead of trusting validation.json",
    )
    args = parser.parse_args()
    raise SystemExit(check(os.path.abspath(args.log_root), args.deep))


if __name__ == "__main__":
    main()
