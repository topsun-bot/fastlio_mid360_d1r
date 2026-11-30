#!/usr/bin/env bash
set -euo pipefail

: "${ROS_DISTRO:?Source ROS2 and this workspace install/setup.bash first.}"
command -v ros2 >/dev/null || { echo "Missing ros2 command." >&2; exit 2; }

output_root=${OUTPUT_ROOT:-"$PWD/mapping_runs"}
stamp=$(date +%Y%m%d_%H%M%S)
output_dir="$output_root/$stamp"
mkdir -p "$output_dir/ros_logs"

export ROS_LOG_DIR="$output_dir/ros_logs"
export OMP_NUM_THREADS=4
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1

printf 'mapping output: %s\n' "$output_dir"
exec ros2 launch pgo mapping.launch.py "sensor:=${SENSOR:-d1r}" "rviz:=${RVIZ:-false}"
