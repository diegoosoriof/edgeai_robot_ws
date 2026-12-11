#!/usr/bin/env bash
set -eo pipefail
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"
source "$WS_DIR/setup_workspace.bash"
# The small per-robot matrix operations fit on a single BLAS thread.
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
# Bound Mesa worker pools when WSL uses software rendering for RViz and lidar.
export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
export ROS_LOG_DIR="$WS_DIR/log/part2"
exec ros2 launch edgeai_rescue rescue_part2.launch.py "$@"
