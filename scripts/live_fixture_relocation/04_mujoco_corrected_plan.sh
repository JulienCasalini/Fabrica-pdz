#!/usr/bin/env bash
# Offline live-fixture-relocation phase-3 simulation.
# Samples a world-frame board pose, applies the production correction patcher
# into a new scratch directory, then runs that corrected motion.pkl in MuJoCo.
# It does not source ROS or contact robot hardware.
set -Eeuo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FAB_DIR="$(cd "$HERE/../.." && pwd)"
CONDA_ENV="${CONDA_ENV:-fabrica-kuka-pdz8}"
CONDA_SH="${CONDA_SH:-$HOME/miniconda3/etc/profile.d/conda.sh}"

[[ -f "$CONDA_SH" ]] || { echo "ERROR: conda setup script not found: $CONDA_SH" >&2; exit 1; }

# The patcher imports matplotlib indirectly.  Keep its cache writable when a
# normal XDG cache is unavailable in an offline/sandboxed run.
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/fabrica_mplcache}"
export XDG_CACHE_HOME="${XDG_CACHE_HOME:-/tmp/fabrica_xdg_cache}"
mkdir -p "$MPLCONFIGDIR" "$XDG_CACHE_HOME"

# shellcheck disable=SC1090
source "$CONDA_SH"
conda activate "$CONDA_ENV"
cd "$FAB_DIR"
exec python -m planning.tools.run_mujoco_fixture_relocation "$@"
