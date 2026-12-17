#!/usr/bin/env bash
# Source from start_real_course.sh to retain both colcon overlays.
set -eo pipefail
bash hardware/tony_course_robot/install_dependencies.sh workstation
source /opt/ros/humble/setup.bash
export MAKEFLAGS="-j${TONY_JOBS:-3}" CMAKE_BUILD_PARALLEL_LEVEL="${TONY_JOBS:-3}"
if grep -Eq '<version>0\.25\.(21|22|23)</version>' /opt/ros/humble/share/tf2/package.xml; then
    compat="${TONY_TF2_COMPAT_ROOT:-$HOME/.cache/tony_slam/geometry2-0.25.20}/install"
    if [[ ! -f "$compat/tf2/lib/libtf2.so" || ! -f "$compat/tf2_ros/lib/libtf2_ros.so" ]]; then
        bash scripts/prepare_course_tf2.sh
    fi
fi

colcon --log-base log/real build --paths third_party/{interbotix_xs_msgs,pan_tilt_msgs} \
    --build-base build/real --install-base install/real --cmake-args -DBUILD_TESTING=OFF
source install/real/local_setup.bash
colcon --log-base log/course build --paths . --packages-select tony_slam \
    --build-base build/course --install-base install/course \
    --cmake-args -DBUILD_TESTING=OFF -DTONY_REAL_ONLY=ON
source install/course/local_setup.bash
python3 - <<'PY'
from interbotix_xs_msgs.srv import OperatingModes
from pan_tilt_msgs.msg import PanTiltCmdDeg
from tony_slam_arm.dependencies import course_tf_environment
from tony_slam_arm import field_targets
course_tf_environment()
PY
robot_ip="$(getent ahostsv4 "${robot##*@}" | awk 'NR==1 {print $1}')"
local_ip="${TONY_LOCAL_IP:-$(ip -4 route get "$robot_ip" | awk '{for(i=1;i<NF;i++) if($i=="src") print $(i+1)}')}"
runtime="$root/build/real-runtime"
python3 scripts/prepare_real_arm_session.py --controller-mode sparse \
    --robot-ip "$robot_ip" --local-ip "$local_ip" --output "$runtime"
if [[ -n ${TONY_DDS_PROFILE:-} ]]; then
    cp "$TONY_DDS_PROFILE" "$runtime/dds.xml"
fi
export ROS_DOMAIN_ID=129 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$runtime/dds.xml"
python3 scripts/course_dds.py "$runtime/dds.xml" "$runtime/view-dds.xml" "$local_ip"
if ! ros2 pkg prefix compressed_image_transport >/dev/null 2>&1; then
    bash scripts/prepare_course_packages.sh "$runtime" view
    dpkg-deb -x "$runtime/ros-humble-compressed-image-transport.deb" "$runtime/view-plugins"
fi
