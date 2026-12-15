# Use EDGEAI_RUNTIME=hardware source ./setup_part1.bash for Dopey's ROS tools.
_EDGEAI_PART1_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$_EDGEAI_PART1_WS/setup_workspace.bash" || return 1
export ROS_LOG_DIR="$_EDGEAI_PART1_WS/log/part1"
unset _EDGEAI_PART1_WS
if [[ "${EDGEAI_RUNTIME:-simulation}" == hardware ]]; then
    # Pixi can leave the simulation domain in the shell. Select Dopey's driver
    # domain before starting any ROS process, including the launch service.
    ROS_DOMAIN_ID="$(python -m edgeai_aruco.part1_hardware)" || return 1
    export ROS_DOMAIN_ID
fi
