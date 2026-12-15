#!/usr/bin/env bash
# Run inside a versioned release. Installing never starts or stops a driver.
set -eo pipefail
base="$HOME/tony_course_real"
release="$(pwd -P)"
hardware="$release/hardware/tony_course_robot"
[[ "$release" == "$base"/releases/* && -s runtime/controllers.yaml && -s runtime/real_robot.urdf ]]
systemctl --user show-environment >/dev/null
exec 8>"$base/install.lock"
flock -n 8 || { echo '另一台工作站正在部署' >&2; exit 1; }
if [[ "$(readlink -f "$base/current")" != "$release" ]]; then
    for unit in tony-arm-{slider-sdk,moveit-direct-backend,mode-refresh,voltage,position-pid} \
                tony-course-{create3-drive,native-drive,runtime-image-relay}; do
        if systemctl --user is-active --quiet "$unit"; then
            echo "检测到运行中的 $unit，不能热替换驱动。请在安全停机后重新部署。" >&2
            exit 1
        fi
    done
fi
[[ -r "$HOME/ros2_ws/install/setup.bash" ]] || { echo '缺少机器人厂商工作区 ~/ros2_ws/install' >&2; exit 1; }
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
bash "$hardware/install_dependencies.sh" robot
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
for pkg in interbotix_xs_sdk interbotix_xsarm_control interbotix_xs_msgs pan_tilt_driver pan_tilt_msgs \
           rplidar_ros realsense2_camera irobot_create_msgs domain_bridge; do
    ros2 pkg prefix "$pkg" >/dev/null || { echo "厂商工作区缺少 $pkg" >&2; exit 1; }
done
test -r "$(ros2 pkg prefix --share interbotix_xsarm_control)/config/px100.yaml"
if [[ ! -f .built || ! -f install/tony_arm_control/lib/libtony_interbotix_arm.so ]]; then
    MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --paths hardware/tony_arm_control \
        --cmake-args -DBUILD_TESTING=OFF
    touch .built
fi
units="$HOME/.config/systemd/user"
dropin=tony-arm-moveit-direct-backend.service.d
mkdir -p "$units/$dropin"
ln -sfnT "$release" "$base/current"
install -m 644 "$hardware"/units/*.service "$hardware/tony-course-native-drive.service" "$units/"
install -m 644 "$hardware/$dropin/course-panel.conf" "$units/$dropin/"
systemctl --user daemon-reload
echo "机器人端部署完成 $release"
