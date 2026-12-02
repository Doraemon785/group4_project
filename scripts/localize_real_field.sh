#!/usr/bin/env bash
# Call after placing the stationary robot inside the saved field.
# Physical navigation uses domains 29/129; Gazebo uses local-only domains 205/206.
set -eo pipefail
case "${1:-}" in
    29|129) localhost=0 ;;
    205|206) localhost=1 ;;
    *) echo "用法：bash scripts/localize_real_field.sh <29|129 真机，205|206 Gazebo>" >&2; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="$1" ROS_LOCALHOST_ONLY="$localhost"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# A new particle cloud resets any previous pose. Request one observation even at rest.
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty '{}'
ros2 service call /request_nomotion_update std_srvs/srv/Empty '{}'
echo "AMCL 已重新撒点。请在 RViz 核对粒子是否聚集，实测激光是否贴合墙面，以及车头朝向。"
