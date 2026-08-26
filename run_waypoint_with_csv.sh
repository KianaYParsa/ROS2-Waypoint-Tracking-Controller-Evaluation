#!/usr/bin/env bash
set -eo pipefail

# Prevent an overlay sourced in the parent shell from leaking into this run.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH

source /opt/ros/humble/setup.bash
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$workspace_dir/install/local_setup.bash"

results_dir="${SIM_WAYP_CSV_DIR:-$workspace_dir/test_runs/csv/legacy_all_in_once}"
case "$results_dir" in
    "$workspace_dir/results"|"$workspace_dir/results/"*)
        echo "Refusing to write a manual/test run into the protected results dataset: $results_dir" >&2
        exit 3
        ;;
esac
mkdir -p "$results_dir"
export SIM_WAYP_CSV_DIR="$results_dir"

echo "CSV output: $results_dir"

exec ros2 launch sim_wayp_plan_tools all_in_once_save_metrics.launch.py
