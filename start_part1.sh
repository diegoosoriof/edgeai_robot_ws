#!/usr/bin/env bash
set -eo pipefail
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"
if [[ "${1:-}" == --hardware ]]; then
    shift
    set -- mode:=hardware "$@"
fi
export EDGEAI_RUNTIME=simulation
for arg in "$@"; do
    case "$arg" in
        mode:=*) EDGEAI_RUNTIME="${arg#mode:=}" ;;
    esac
done
source "$WS_DIR/setup_workspace.bash"
export ROS_LOG_DIR="$WS_DIR/log/part1"
exec ros2 launch edgeai_robot_description part1.launch.py "$@"
