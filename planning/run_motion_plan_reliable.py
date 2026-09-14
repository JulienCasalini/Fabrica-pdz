"""Retry full motion planning across deterministic seeds and validate the winner.

Existing valid motion artifacts are backed up and restored if every attempt
fails. A generated plan is accepted only after the independent dense insertion
replay succeeds.
"""

import argparse
import json
import os
import shutil
import sys
import tempfile
from time import time

project_base_dir = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
)
sys.path.append(project_base_dir)

from planning.run_motion_plan import run_motion_plan
from planning.validate_assembly_motion import validate


ARTIFACT_NAMES = ("commands.pkl", "motion.pkl", "validation.json")
STATS_NAME = "stats.json"


def _write_attempts(log_dir, attempts):
    stats_path = os.path.join(log_dir, "stats.json")
    with open(stats_path, "r") as fp:
        stats = json.load(fp)
    stats["motion_plan_attempts"] = attempts
    with open(stats_path, "w") as fp:
        json.dump(stats, fp)


def run_reliable(assembly_dir, log_dir, optimized, seeds, verbose=False, optimize_singularity=None,
                 repair_transport=None):
    attempts = []
    with tempfile.TemporaryDirectory(prefix="fabrica_motion_backup_") as backup_dir:
        backed_up = []
        for name in ARTIFACT_NAMES:
            source = os.path.join(log_dir, name)
            if os.path.exists(source):
                shutil.copy2(source, os.path.join(backup_dir, name))
                backed_up.append(name)
        stats_path = os.path.join(log_dir, STATS_NAME)
        shutil.copy2(stats_path, os.path.join(backup_dir, STATS_NAME))

        for seed in seeds:
            t_start = time()
            try:
                run_motion_plan(
                    assembly_dir, log_dir, optimized, seed, verbose=verbose,
                    optimize_singularity=optimize_singularity,
                    repair_transport=repair_transport,
                )
                report = validate(assembly_dir, log_dir, verbose=verbose)
                if not report["success"]:
                    raise RuntimeError(
                        f"dense validation failed: {report['failures']}"
                    )
                with open(os.path.join(log_dir, "validation.json"), "w") as fp:
                    json.dump(report, fp, indent=2)
                attempts.append({
                    "seed": seed,
                    "success": True,
                    "time": round(time() - t_start, 2),
                })
                _write_attempts(log_dir, attempts)
                print(f"success=true seed={seed} attempts={len(attempts)}")
                return True
            except Exception as exc:
                attempts.append({
                    "seed": seed,
                    "success": False,
                    "time": round(time() - t_start, 2),
                    "error": f"{type(exc).__name__}: {exc}",
                })
                print(f"success=false seed={seed} error={type(exc).__name__}: {exc}")

        for name in ARTIFACT_NAMES:
            target = os.path.join(log_dir, name)
            backup = os.path.join(backup_dir, name)
            if name in backed_up:
                shutil.copy2(backup, target)
            elif os.path.exists(target):
                os.remove(target)
        shutil.copy2(os.path.join(backup_dir, STATS_NAME), stats_path)
        _write_attempts(log_dir, attempts)
    return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--assembly-dir", required=True)
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--optimized", action="store_true")
    parser.add_argument("--seeds", default="0,1,2,3,4")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument(
        "--optimize-singularity", choices=["auto", "on", "off"], default="auto",
        help="transport singularity recovery: auto follows config.STOMP_ENABLED",
    )
    parser.add_argument(
        "--repair-transport", choices=["auto", "on", "off"], default="auto",
        help="transport trajectory repair (branch reconcile + inflation replan): "
             "auto follows config.TRANSPORT_REPAIR_ENABLED",
    )
    args = parser.parse_args()
    seeds = [int(value) for value in args.seeds.split(",") if value.strip()]
    if not seeds:
        parser.error("--seeds must contain at least one integer")
    optimize_singularity = {"auto": None, "on": True, "off": False}[args.optimize_singularity]
    repair_transport = {"auto": None, "on": True, "off": False}[args.repair_transport]
    if not run_reliable(
        args.assembly_dir, args.log_dir, args.optimized, seeds, args.verbose,
        optimize_singularity=optimize_singularity,
        repair_transport=repair_transport,
    ):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
