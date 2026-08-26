#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$workspace_dir"

# Prevent a different ROS overlay from leaking into this Gazebo session.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH

set +u
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/local_setup.bash"
set -u

export LIBGL_ALWAYS_SOFTWARE=1
export MESA_GL_VERSION_OVERRIDE=3.3

exec ign gazebo -v 4 -r ackermann_steering.sdf
