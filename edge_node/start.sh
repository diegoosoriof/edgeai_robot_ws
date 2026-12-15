#!/usr/bin/env bash
# Run from the repository checkout without building ROS on Edge.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPATH="$here/../src/edgeai_rescue:$here/../src/edgeai_aruco${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if (( $# == 0 )); then
    set -- watch
fi
for python in "$here/.venv/bin/python" python3 /usr/bin/python3; do
    if "$python" -c 'import sys, numpy, yaml; sys.exit(sys.version_info < (3, 10))' 2>/dev/null; then
        exec "$python" -u "$here/station.py" "$@"
    fi
done
echo "Use Python 3.10+ and install edge_node/requirements.txt. See edge_node/README.md." >&2
exit 1
