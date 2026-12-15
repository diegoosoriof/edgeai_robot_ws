#!/usr/bin/env bash
# Hardware only. Keep the simulation launcher and its network profiles separate.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
export EDGEAI_RUNTIME=hardware
source ./setup_workspace.bash
exec python -u -m edgeai_rescue.part2_robot "$@"
