#!/usr/bin/env bash
set -eo pipefail
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"
if [[ "${1:-}" == --hardware ]]; then
    shift
    set -- mode:=hardware "$@"
fi
export EDGEAI_RUNTIME=simulation
robot_count=
edge_explicit=false
for arg in "$@"; do
    case "$arg" in
        mode:=*) EDGEAI_RUNTIME="${arg#mode:=}" ;;
        robot_count:=*) robot_count="${arg#robot_count:=}" ;;
        edge_ssh:=*) edge_explicit=true ;;
    esac
done
if [[ "$EDGEAI_RUNTIME" == hardware && "${robot_count:-1}" == 1 && "$edge_explicit" == false \
      && -n "${EDGEAI_SSH_CONTROL:-}" ]]; then
    set -- "$@" "edge_ssh:=${EDGE_SSH:?Missing edge_session.sh target}"
fi
source "$WS_DIR/setup_part1.bash"
exec ros2 launch edgeai_robot_description part1.launch.py "$@"
