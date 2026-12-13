#!/usr/bin/env bash
# Grumpy robot launcher. Start tested core commands or all five configured modules.
set -Eeuo pipefail

BASE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_WS="${ROBOT_WS:-$HOME/dd2419_ws}"
BRIDGE_WS="${BRIDGE_WS:-$HOME/robot_bridge_ws}"
# Runs with the ROBOT_WS Pixi environment, which provides robp_interfaces.
VELOCITY_ADAPTER="$BASE/src/edgeai_robot_description/scripts/velocity_adapter.py"
LOCK_FILE="/tmp/grumpy_robot_start_${UID}.lock"
LOG_ROOT="${ROBOT_LOG_DIR:-$HOME/robot_logs}"
MODE="${1:---all}"

if [[ "$MODE" != --all && "$MODE" != --core ]]; then
  echo "Usage: $0 [--core|--all]" >&2
  exit 2
fi

REALSENSE_TASK=realsense
LIDAR_TASK=lidar

if [[ -f "$BASE/robot.env" ]]; then
  # Configuration is local and controlled by the robot administrator.
  # shellcheck disable=SC1091
  source "$BASE/robot.env"
fi

for executable in pixi flock setsid pgrep ps awk; do
  command -v "$executable" >/dev/null || { echo "Missing command: $executable" >&2; exit 1; }
done
[[ -d "$ROBOT_WS" ]] || { echo "Missing ROS workspace: $ROBOT_WS" >&2; exit 1; }
[[ -f "$VELOCITY_ADAPTER" ]] || { echo "Missing velocity adapter: $VELOCITY_ADAPTER" >&2; exit 1; }
[[ -f "$BRIDGE_WS/src/robot_odometry/robot_odometry/odometry_node.py" ]] || { echo "Missing odometry node" >&2; exit 1; }

if [[ "$MODE" == --all ]]; then
  [[ -n "${REALSENSE_TASK:-}" && -n "${LIDAR_TASK:-}" ]] || {
    echo "RealSense/LiDAR Pixi task names missing." >&2
    echo "Copy robot.env.example to robot.env or use verified default tasks realsense/lidar." >&2
    echo "Or run './robot_start.sh --core' for verified Phidgets + Odometry + Adapter." >&2
    exit 2
  }
  # Verify configured task names exist before starting any drivers.
  task_list="$(cd "$ROBOT_WS" && pixi task list 2>/dev/null)" || {
    echo "Unable to read Pixi tasks in $ROBOT_WS" >&2; exit 1;
  }
  for task in "$REALSENSE_TASK" "$LIDAR_TASK"; do
    if [[ ! "$task" =~ ^[a-zA-Z0-9_-]+$ ]]; then
      echo "Invalid Pixi task name: $task" >&2
      exit 2
    fi
    if ! grep -Eq "^${task}[[:space:]]" <<< "$task_list"; then
      echo "Cannot verify Pixi task '$task'; check 'pixi task list'." >&2
      exit 2
    fi
  done
fi

exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  echo "Another robot_start.sh already holds the startup lock. Do not start twice." >&2
  exit 1
fi

# Do not steal ownership of nodes started manually in other SSH terminals.
for pattern in 'velocity_adapter.py' 'odometry_node.py' '/robp_phidgets/robp_phidgets' 'realsense2_camera_node' 'rplidar_node'; do
  # Match processes but exclude current shell command line and process inspection.
  existing="$(pgrep -af "$pattern" || true)"
  if [[ -n "$existing" ]]; then
    echo "Existing robot process found; stop it manually before using this launcher:" >&2
    echo "$existing" >&2
    exit 1
  fi
done

mkdir -p "$LOG_ROOT"
SESSION_DIR="$LOG_ROOT/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION_DIR"
declare -a children=()
declare -a names=()
cleaning=0

# Inspect the entire process group rather than just its leader. A leader may
# remain temporarily as a zombie until it is reaped, which is not an active node.
process_group_active() {
  local pgid="$1"
  ps -eo pgid=,stat= | awk -v target="$pgid" '
    $1 == target && $2 !~ /^Z/ { found=1; exit }
    END { exit(found ? 0 : 1) }
  '
}

stop_all() {
  (( cleaning == 0 )) || return 0
  cleaning=1
  trap - INT TERM EXIT
  echo
  echo "Stopping launched modules (Adapter first, then drivers)..."
  for ((i=${#children[@]}-1;i>=0;i--)); do
    local_pid="${children[$i]}"
    echo "Stopping ${names[$i]} (process group $local_pid)"
    kill -TERM -- "-$local_pid" 2>/dev/null || true
  done

  # Allow ROS 2 launch, Pixi, and Python nodes time to shut down normally.
  # Never SIGKILL or claim a process exited until the entire group is inactive.
  deadline=$((SECONDS + 10))
  while (( SECONDS < deadline )); do
    any_active=0
    for pgid in "${children[@]}"; do
      if process_group_active "$pgid"; then
        any_active=1
        break
      fi
    done
    (( any_active == 0 )) && break
    sleep 0.25
  done

  all_stopped=1
  for ((i=${#children[@]}-1;i>=0;i--)); do
    local_pid="${children[$i]}"
    if process_group_active "$local_pid"; then
      echo "WARNING: ${names[$i]} still has active processes in group $local_pid; inspect before restart." >&2
      all_stopped=0
    else
      # Reap direct child when it is finished, to avoid a zombie false alarm.
      wait "$local_pid" 2>/dev/null || true
      echo "Stopped ${names[$i]}"
    fi
  done
  if (( all_stopped == 1 )); then
    echo "All launched process groups exited. Confirm motors are physically stopped."
  else
    echo "Stop signals sent, but some processes remain. Do not restart until inspected." >&2
  fi
}
trap stop_all INT TERM EXIT

start_module() {
  local name="$1"; shift
  echo "Starting $name: $*"
  ( cd "$ROBOT_WS" && exec setsid "$@" ) >"$SESSION_DIR/${name}.log" 2>&1 &
  local pid=$!
  children+=("$pid")
  names+=("$name")
  sleep 2
  if ! kill -0 "$pid" 2>/dev/null; then
    echo "ERROR: $name exited during startup; see $SESSION_DIR/${name}.log" >&2
    exit 1
  fi
  echo "  PID=$pid, log=$SESSION_DIR/${name}.log"
}

# Startup order: hardware drivers, odometry, and motion adapter LAST.
start_module phidgets pixi run --frozen phidgets
if [[ "$MODE" == --all ]]; then
  start_module realsense pixi run --frozen "$REALSENSE_TASK"
  start_module lidar pixi run --frozen "$LIDAR_TASK"
fi
start_module odometry pixi run --frozen python "$BRIDGE_WS/src/robot_odometry/robot_odometry/odometry_node.py"
# Static sensor transforms
if [[ "$MODE" == --all ]]; then
  start_module tf_camera pixi run --frozen ros2 run tf2_ros static_transform_publisher --x 0.08987 --y 0.01750 --z 0.10456 --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id realsense_camera_link
  start_module tf_lidar pixi run --frozen ros2 run tf2_ros static_transform_publisher --x 0 --y 0.09 --z 0.12 --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id lidar_link
  start_module tf_imu pixi run --frozen ros2 run tf2_ros static_transform_publisher --x 0.00107 --y 0 --z 0.02361 --roll 3.141592653589793 --pitch 0 --yaw 1.5707963267948966 --frame-id base_link --child-frame-id imu_link
fi

start_module velocity_adapter pixi run --frozen python "$VELOCITY_ADAPTER"

echo
echo "Launcher running. Logs: $SESSION_DIR"
echo "This is a supervised launch, not a proof of sensor/topic readiness."
echo "Keep this terminal OPEN. Ctrl+C shuts down launched processes."
echo "No motion commands are sent by this launcher."

# Wait and report unexpected module exit; fail closed by stopping the rest.
while :; do
  sleep 1
  for i in "${!children[@]}"; do
    if ! kill -0 "${children[$i]}" 2>/dev/null; then
      echo "ERROR: ${names[$i]} exited unexpectedly. Stopping launched modules." >&2
      exit 1
    fi
  done
done
