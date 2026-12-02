#!/usr/bin/env bash
set -eo pipefail
deployment_dir="${TONY_SLAM_DEPLOY_DIR:-$HOME/tony_slam_deploy/robot129_20261027}"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$deployment_dir/install/setup.bash"
export ROS_DOMAIN_ID=29 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="$deployment_dir/deps/ompl170/opt/ros/humble/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
exec ros2 launch "$(dirname "$(realpath "$0")")/manual_fixed_field.launch.py"
