#!/usr/bin/env bash
set -euo pipefail

log_root="${GO2_LOG_DIR:-/home/ws/logs}"
mkdir -p "$log_root"
log_dir="$(mktemp -d "$log_root/exploration_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
mkdir -p "$log_dir/ros"

export ROS_LOG_DIR="$log_dir/ros"

printf 'Saving launch output to %s/console.log\n' "$log_dir"
printf 'Saving per-node ROS logs to %s/ros\n' "$log_dir"

ros2 launch go2_bringup exploration.launch.py "$@" 2>&1 | tee "$log_dir/console.log"
