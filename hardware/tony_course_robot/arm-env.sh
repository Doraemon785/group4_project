source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
release="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
source "$release/install/local_setup.bash"
export ROS_DOMAIN_ID=129 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$release/runtime/dds.xml"
