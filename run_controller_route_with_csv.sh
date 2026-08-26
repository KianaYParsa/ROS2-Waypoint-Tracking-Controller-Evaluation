#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 2 ]]; then
    echo "Usage: $0 <pure_pursuit|stanley|follow_the_carrot> <easy|medium|hard>" >&2
    exit 2
fi

controller="$1"
difficulty="$2"
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

case "$controller" in
    pure_pursuit|stanley|follow_the_carrot)
        ;;
    *)
        echo "Unknown controller: $controller" >&2
        exit 2
        ;;
esac

case "$difficulty" in
    easy|medium|hard)
        ;;
    *)
        echo "Unknown route difficulty: $difficulty" >&2
        exit 2
        ;;
esac

waypoint_file="custom_${difficulty}_track.csv"
default_test_dir="$workspace_dir/test_runs/csv/$controller/$difficulty"
# Manual and visualization runs must not mix with the final 10-run dataset.
# The final collector explicitly overrides SIM_WAYP_CSV_DIR to write to results.
results_dir="${SIM_WAYP_CSV_DIR:-$default_test_dir}"
ros_log_dir="$workspace_dir/log/$controller/$difficulty"

case "$results_dir" in
    "$workspace_dir/results"|"$workspace_dir/results/"*)
        if [[ "${SIM_WAYP_FINAL_COLLECTION:-0}" != "1" ]]; then
            echo "Refusing to write a manual/test run into the protected results dataset: $results_dir" >&2
            echo "Use $workspace_dir/run_complete_to_10.sh for final dataset collection." >&2
            exit 3
        fi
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

echo "Controller: $controller"
echo "Waypoint route: $waypoint_file"
echo "CSV output: $results_dir"

exec ros2 launch sim_wayp_plan_tools controller_with_csv.launch.py \
    controller:="$controller" \
    waypoint_file:="$waypoint_file" \
    use_rviz:="$use_rviz"
