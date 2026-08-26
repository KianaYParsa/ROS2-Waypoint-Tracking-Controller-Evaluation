#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
results_dir="${SIM_WAYP_CSV_DIR:-$workspace_dir/test_runs/csv/follow_the_carrot/sim_waypoints3}"
ros_log_dir="$workspace_dir/log/follow_the_carrot"

case "$results_dir" in
    "$workspace_dir/results"|"$workspace_dir/results/"*)
        echo "Refusing to write a manual/test run into the protected results dataset: $results_dir" >&2
        exit 3
        ;;
esac

mkdir -p "$results_dir" "$ros_log_dir"

# Prevent an overlay sourced in the parent shell from leaking into this run.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH

set +u
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/local_setup.bash"
set -u

use_rviz=false
if ros2 pkg prefix rviz2 >/dev/null 2>&1 && \
    [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    use_rviz=true
fi

export SIM_WAYP_CSV_DIR="$results_dir"
export ROS_LOG_DIR="$ros_log_dir"

exec ros2 launch sim_wayp_plan_tools controller_with_csv.launch.py \
    controller:=follow_the_carrot \
    waypoint_file:=sim_waypoints3.csv \
    use_rviz:="$use_rviz"
