#!/usr/bin/env bash
set -euo pipefail
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"
export EDGEAI_RUNTIME=simulation
if [[ "${1:-}" == --hardware ]]; then
    EDGEAI_RUNTIME=hardware
    shift
fi
source "$WS_DIR/setup_part1.bash"

trigger() {
    local response
    response="$(timeout 15 ros2 service call "$1" std_srvs/srv/Trigger '{}')" || return
    printf '%s\n' "$response"
    [[ "$response" == *"success=True"* ]]
}

case "${1:-}" in
  start)
    if [[ "$EDGEAI_RUNTIME" == hardware ]]; then
      trigger /part1/preflight
    else
      echo 'Waiting for simulated robot odometry/TF...'
      timeout 120 ros2 topic echo /tf tf2_msgs/msg/TFMessage --once >/dev/null
    fi
    state="$(timeout 15 ros2 lifecycle get /robot1/slam_toolbox)"
    if [[ "$state" == unconfigured* ]]; then
      timeout 15 ros2 lifecycle set /robot1/slam_toolbox configure
      state="$(timeout 15 ros2 lifecycle get /robot1/slam_toolbox)"
    fi
    if [[ "$state" == inactive* ]]; then
      timeout 15 ros2 lifecycle set /robot1/slam_toolbox activate
    elif [[ "$state" != active* ]]; then
      printf 'Unexpected SLAM lifecycle state: %s\n' "$state" >&2
      exit 1
    fi
    echo 'Starting Nav2 on the new live map...'
    if ! trigger /lifecycle_manager_navigation/is_active; then
      navigation="$(timeout 45 ros2 service call /lifecycle_manager_navigation/manage_nodes \
        nav2_msgs/srv/ManageLifecycleNodes '{command: 0}')"
      printf '%s\n' "$navigation"
      if [[ "$navigation" != *"success=True"* ]]; then
        echo 'Nav2 failed to activate. Stage 1 has not started.' >&2
        exit 1
      fi
    fi
    trigger /part1/start
    ;;
  save)
    latest_run="${PART1_OUTPUT_ROOT:-runs/part1}/latest_run.txt"
    if [[ ! -r "$latest_run" ]] || ! run_dir="$(< "$latest_run")" || [[ ! -d "$run_dir" ]]; then
      echo 'No current run directory. Start first.' >&2
      exit 1
    fi
    submission="$run_dir/submission"
    finish="$(timeout 15 ros2 service call /part1/finish std_srvs/srv/Trigger '{}')"
    printf '%s\n' "$finish"
    if [[ "$finish" != *"success=True"* || "$finish" != *"$submission"* ]]; then
      echo 'The Stage 1 recorder did not acknowledge a finish for this run.' >&2
      exit 1
    fi
    if ! timeout 30 bash -c 'until test -d "$1"; do sleep .25; done' stage1 "$submission"; then
      echo 'Stage 1 has not exported yet. Check for a shared map and verified explorer standstill.' >&2
      exit 1
    fi
    printf 'Stage 1 submission saved in %s\n' "$submission"
    python - "$run_dir/timing_summary.json" <<'PY'
import json
from pathlib import Path
import sys
import time

from edgeai_aruco.stage1_upload import SSH_TIMEOUT

summary = Path(sys.argv[1])
deadline = time.monotonic() + SSH_TIMEOUT + 5
while upload := json.loads(summary.read_text()).get('edge_upload'):
    if upload['state'] == 'uploaded':
        print('Edge verified Robot 1 snapshot at', upload['destination'])
        break
    if upload['state'] == 'failed':
        sys.exit(f"Edge upload failed: {upload['error']}. Repeat Save to retry this snapshot.")
    if time.monotonic() >= deadline:
        sys.exit('Edge upload is unconfirmed. Keep the launch running and check status.')
    time.sleep(.25)
PY
    ;;
  status)
    timeout 15 ros2 lifecycle get /robot1/slam_toolbox
    timeout 10 ros2 topic echo /part1/summary std_msgs/msg/String --qos-durability transient_local --once
    ;;
  preflight)
    trigger /part1/preflight
    ;;
  *)
    echo "Usage: $0 [--hardware] {preflight|start|save|status}" >&2
    exit 2
    ;;
esac
