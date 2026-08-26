#!/usr/bin/env bash
set -eo pipefail

cd ~/sim_wayp_ws

# Prevent an overlay sourced in the parent shell from leaking into this run.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH

source /opt/ros/humble/setup.bash
source ~/sim_wayp_ws/install/local_setup.bash

ign gazebo -v 4 -r -s ackermann_steering.sdf
