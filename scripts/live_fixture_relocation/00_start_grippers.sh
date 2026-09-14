#!/usr/bin/env bash
# Terminal D -- start the dual servo grippers ONCE and leave them running for the
# whole live-fixture-relocation session. Run this in its own terminal, before
# 01/02/03; leave it running (foreground) and Ctrl-C it when you're done for the day.
#
# 01/02/03 (via _lib.sh:frlr_gripper_start) detect this node and just use it --
# they no longer launch/kill their own copy of the gripper node when this is up,
# which is what used to race and leave the serial ports "Device or resource busy".
#
# Run:      scripts/live_fixture_relocation/00_start_grippers.sh
set -Eeuo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_lib.sh
source "$HERE/_lib.sh"

if frlr_gripper_running; then
  frlr_die "gripper node(s) already running (ros2 node list shows /left or /right gripper_controller) -- nothing to do"
fi

frlr_say "start dual grippers (servo_gripper) -- foreground, Ctrl-C to stop"
set +eu
if [[ -f "$GRIPPER_ENV" ]]; then
  # shellcheck disable=SC1090
  source "$GRIPPER_ENV"
else
  frlr_warn "gripper env not found: $GRIPPER_ENV"
fi
set -eu

exec ros2 launch servo_gripper dual_grippers.launch.py
