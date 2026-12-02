#!/usr/bin/env bash
set -e
repo="$(cd "$(dirname "$0")/../.." && pwd)"
viewer_root="${ROBOT129_VIEWER_ROOT:-$repo/artifacts/robot129_20261027}"
source /opt/ros/humble/setup.bash
source "$viewer_root/local_install/setup.bash"
export ROS_DOMAIN_ID=29 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec ros2 launch "$repo/hardware/tony_course_robot/manual_fixed_view.launch.py" \
    description_file:="$viewer_root/viewer_description_step_test.urdf"
