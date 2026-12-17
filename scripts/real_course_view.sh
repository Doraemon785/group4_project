#!/usr/bin/env bash
# Independent console process. Never start a course or send a reset here.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
source /opt/ros/humble/setup.bash
source install/real/local_setup.bash
source install/course/local_setup.bash
export ROS_DOMAIN_ID=129 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/build/real-runtime/view-dds.xml"
plugins="$PWD/build/real-runtime/view-plugins/opt/ros/humble"
if [[ -d "$plugins" ]]; then
    export AMENT_PREFIX_PATH="$plugins:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$plugins/lib:$LD_LIBRARY_PATH"
fi
exec ros2 launch tony_slam real_course_view.launch.py
