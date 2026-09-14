#!/usr/bin/env bash
# PART 2 of 3 -- RIGHT arm (move / lbr_two / right wrist cam) start-of-session lock-on.
#
# Same five steps as part 1 for the move arm; writes  $FIX/move_board_pose.json.
# Run this AFTER 01_left_hold_lockon.sh (the JTC cycle it does clears the stale seam the
# hold arm's motion left on the move arm).
#
# Needs rig terminals A (RealSense), B (hardware), C (move_group) already up. No gripper.
#
# Run:      scripts/live_fixture_relocation/02_right_move_lockon.sh [--plan NAME]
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

frlr_start_log "02_right_move_lockon"
frlr_env
trap frlr_gripper_stop EXIT
frlr_gripper_start
frlr_run_lockon move right
