#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
export EDGEAI_RUNTIME=hardware
# The parked worker selects its own domain. setup_part1.bash is for Dopey.
source ./setup_workspace.bash
exec python -u -m edgeai_aruco.parked_robot "$@"
