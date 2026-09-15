#!/usr/bin/env bash
# PART 1 of 3 -- LEFT arm (hold / lbr_one / left wrist cam) start-of-session lock-on.
#
# Plans viewpoints from the arm's live pose, keeps the first seven by default, runs the
# stale-lead-in guard, cycles the JTC, then drives those lock-on viewpoints and
# writes  $FIX/hold_board_pose.json.
#
# Needs rig terminals A (RealSense), B (hardware), C (move_group) already up. No gripper.
#
# Run:      scripts/live_fixture_relocation/01_left_hold_lockon.sh [--plan NAME]
# Options (env):  PLAN=<name>  JTC_TIME_SCALE=4  SEAM_TOL_DEG=1.0  ASSUME_YES=1  FORCE_NOMINAL=1
set -Eeuo pipefail
while (($#)); do
  case "$1" in
    --plan) (($# >= 2)) || { echo "missing value for --plan" >&2; exit 2; }; PLAN="$2"; shift 2 ;;
    --plan=*) PLAN="${1#*=}"; [[ -n "$PLAN" ]] || { echo "empty value for --plan" >&2; exit 2; }; shift ;;
    *) echo "unknown option: $1 (supported: --plan NAME)" >&2; exit 2 ;;
  esac
done
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_lib.sh
source "$HERE/_lib.sh"

frlr_start_log "01_left_hold_lockon"
frlr_env
trap frlr_gripper_stop EXIT
frlr_gripper_start
frlr_run_lockon hold left
