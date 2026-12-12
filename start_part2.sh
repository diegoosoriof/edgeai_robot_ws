#!/usr/bin/env bash
set -eo pipefail
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"
EDGEAI_RUNTIME=simulation source "$WS_DIR/setup_workspace.bash"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
export ROS_LOG_DIR="$WS_DIR/log/part2"
exec ros2 launch edgeai_rescue rescue_part2.launch.py "$@"
