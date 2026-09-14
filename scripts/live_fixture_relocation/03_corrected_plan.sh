#!/usr/bin/env bash
# PART 3 of 3 -- combine the two board poses, patch and validate the corrected plan,
# then hand execution to the ROS run_corrected_plan.sh wrapper.
#
#   1. combine  $FIX/{hold,move}_board_pose.json  ->  $FIX/fixture_pose_correction.json
#      (prints per-arm + combined dx/dy/dyaw)                         [REVIEW GATE]
#   2. patch    planning.patch_motion_for_fixture_correction  ->  $SCRATCH/{motion.pkl,correction_report.json}
#      (reviews hover/descent/grasp/lift paths, report/hash, and all five pickups)
#   3. validate planning.tools.validate_corrected_fixture_plan              [NO MOTION]
#   4. play     via the ROS run_corrected_plan.sh validation wrapper
#
# Needs rig terminals A B C up; also D (servo grippers) when WITH_GRIPPER=1.
# Run 01_left_hold_lockon.sh and 02_right_move_lockon.sh first.
#
# Run:      scripts/live_fixture_relocation/03_corrected_plan.sh [--plan NAME] [--gripper] [--yield] [--no-preview-moveit]
# Options (env):
#   PLAN=<name>              which log dir under logs/kuka_pdz8_cm_aruco/
#   ASSEMBLY_DIR=<path>      --assembly-dir for the patcher (default assets/fabrica/plumbers_block)
#   ZERO_YAW=1               zero dyaw after combine, keep dx/dy (noisy single-vp yaw)
#   SCRATCH=<dir>            patched-plan output dir (default /tmp/<plan>_corrected_<ts>, must not exist)
#   EXEC_SCRATCH=<dir>       fresh wrapper execution output dir (default ${SCRATCH}_execution)
#   EXEC_TIME_SCALE=1        executor --time-scale (1 = plan nominal; raise to slow a first pass)
#   WITH_GRIPPER=1           executor --gripper (needs term D + this shell's gripper env)
#   --gripper                same as WITH_GRIPPER=1
#   --yield                  pass --yield to the FRI executor node
#   --preview-moveit         plan-only RViz review of each ranked IK goal (default)
#   --no-preview-moveit      skip the review and use the legacy local IK selection
#   INTERACTIVE_MOVEIT=1     prompt y/n per pickup candidate in the MoveIt review instead of
#                            auto-accepting the top-ranked candidate (default: auto-accept, no prompt)
#   ROS_RUN_CORRECTED_PLAN   authoritative ROS patch/verify/execute wrapper path
#   ASSUME_YES=1             auto-approve both review gates (non-interactive)
set -Eeuo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_lib.sh
source "$HERE/_lib.sh"

while (($#)); do
  case "$1" in
    --plan)
      (($# >= 2)) || frlr_die "missing value for --plan"
      PLAN="$2"
      shift 2
      ;;
    --plan=*)
      PLAN="${1#*=}"
      [[ -n "$PLAN" ]] || frlr_die "empty value for --plan"
      shift
      ;;
    --gripper)
      WITH_GRIPPER=1
      shift
      ;;
    --yield)
      YIELD_EXECUTOR=1
      shift
      ;;
    --preview-moveit)
      PREVIEW_MOVEIT=1
      shift
      ;;
    --no-preview-moveit)
      PREVIEW_MOVEIT=0
      shift
      ;;
    *)
      frlr_die "unknown option: $1 (supported: --plan NAME, --gripper, --yield, --preview-moveit, --no-preview-moveit)"
      ;;
  esac
done

frlr_start_log "03_corrected_plan"
frlr_env
trap frlr_gripper_stop EXIT
frlr_gripper_start
frlr_start_moveit_preview
frlr_run_corrected
