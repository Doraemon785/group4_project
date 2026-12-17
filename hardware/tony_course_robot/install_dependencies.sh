#!/usr/bin/env bash
# Called on the corresponding host. The robot already has its OEM ROS workspace.
set -eo pipefail
packages=(build-essential cmake python3-colcon-common-extensions python3-yaml
          python3-opencv python3-numpy ros-humble-cv-bridge ros-humble-rmw-fastrtps-cpp
          ros-humble-controller-manager ros-humble-joint-trajectory-controller)
case "$1" in
 workstation)
    packages+=(patch qtbase5-dev libopencv-dev ros-humble-ompl libyaml-cpp-dev
        python3-scipy python3-pyqt5 openssh-client iproute2
        ros-humble-{ros-base,rviz2,moveit,moveit-servo,robot-localization,nav2-bringup,navigation2}
        ros-humble-{gazebo-ros-pkgs,image-geometry,laser-geometry,sensor-msgs-py,tf2-eigen,rosidl-default-generators})
    ;;
 compute)
    packages+=(patch libopencv-dev python3-scipy ros-humble-ompl
        ros-humble-{filters,nav2-bringup,navigation2,moveit-ros-move-group,moveit-kinematics}
        ros-humble-{moveit-planners-ompl,moveit-simple-controller-manager,robot-state-publisher}
        ros-humble-{gazebo-msgs,laser-geometry,sensor-msgs-py,tf2-eigen})
    ;;
 robot)
    packages+=(ros-humble-domain-bridge ros-humble-hardware-interface ros-humble-moveit-msgs)
    # Keep OEM drivers when present in the robot overlay.
    for pkg in irobot_create_msgs rplidar_ros realsense2_camera; do
        ros2 pkg prefix "$pkg" >/dev/null 2>&1 || packages+=("ros-humble-${pkg//_/-}")
    done
    ;;
 *) exit 2 ;;
esac
missing=()
for package in "${packages[@]}"; do
    if [[ $(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null || true) != installed ]]; then
        missing+=("$package")
    fi
done
if (( ${#missing[@]} )); then
    echo "需要安装 $1 依赖 ${missing[*]}"
    [[ ${TONY_NO_APT:-0} != 1 ]] || exit 1
    sudo apt-get update
    sudo apt-get install --no-remove -y "${missing[@]}"
fi
