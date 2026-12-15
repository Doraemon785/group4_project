#!/usr/bin/env bash
# Run from the installed release on the robot.
set -eo pipefail
supported="$1"
release="$HOME/tony_course_real/current"
robot_course="$release/hardware/tony_course_robot"
arm_env="$release/arm-env.sh"
relay="$robot_course/camera_relay.py"
bridge=/opt/ros/humble/lib/domain_bridge/domain_bridge
bridge_lib=/opt/ros/humble/lib
run_arm_startup() { python3 "$robot_course/startup_arm.py" "$@"; }
for file in "$arm_env" "$relay" "$bridge" "$bridge_lib/libdomain_bridge.so" "$robot_course/create3_bridge.yaml"; do
    [[ -r "$file" ]] || { echo "缺少真机部署文件 $file" >&2; exit 1; }
done
for unit in tony-robot129-{stack,control,sensors,chain} tony-course-create3-observe tony-course-runtime-bridge tony-course-real-bridge tony-course-create3 \
    tony-course-rplidar tony-course-runtime-lidar tony-course-real-lidar tony-lidar-tuned \
    tony-course-rgbd tony-course-runtime-camera tony-course-real-rgbd \
    tony-course-runtime-gimbal tony-course-runtime-gimbal-v2 tony-camera-debug-gimbal; do
    if systemctl --user is-active --quiet "$unit"; then
        echo "其他真机驱动或测试会话正在运行，请先停止 $unit" >&2
        exit 1
    fi
done
if [[ "$supported" != yes ]] && ! systemctl --user is-active --quiet tony-course-gimbal; then
    echo '云台尚未启动。确认其转动范围清空后，用 --supported 启动。' >&2
    exit 1
fi
if ! systemctl --user is-active --quiet tony-arm-slider-sdk; then
    [[ "$supported" == yes ]] || { echo "SDK 未启动，请托稳后使用 --supported。" >&2; exit 1; }
    systemctl --user start tony-arm-slider-sdk
fi
source "$arm_env"
arm_args=()
[[ "$supported" != yes ]] || arm_args+=(--supported)
systemctl --user is-active --quiet tony-arm-moveit-direct-backend || arm_args+=(--without-controller)
run_arm_startup "${arm_args[@]}"
systemctl --user start tony-arm-moveit-direct-backend
run_arm_startup --controller
systemctl --user start tony-arm-mode-refresh

ensure_unit() {
    local unit="$1"
    shift
    if systemctl --user is-active --quiet "$unit"; then
        return
    fi
    # Keep default discovery on the two-domain bridge so it can see Create 3.
    local extra=()
    if [[ "$unit" != tony-course-create3-drive ]]; then
        extra+=("--setenv=FASTRTPS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE")
    fi
    systemd-run --user "${extra[@]}" --collect --unit="$unit" \
        --setenv=ROS_DOMAIN_ID=129 --setenv=ROS_LOCALHOST_ONLY=0 \
        --setenv="AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH" --setenv="PYTHONPATH=${PYTHONPATH:-}" \
        --setenv="LD_LIBRARY_PATH=${LD_LIBRARY_PATH:-}" "$@"
}
# Retain an already running instance. Do not restart hardware that is healthy.
ensure_unit tony-course-create3-drive /usr/bin/env "LD_LIBRARY_PATH=$bridge_lib:$LD_LIBRARY_PATH" \
    "AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH" ROS_LOCALHOST_ONLY=0 "$bridge" "$robot_course/create3_bridge.yaml"
systemctl --user start tony-course-native-drive
ros_cli="$(command -v ros2)"
ensure_unit tony-course-lidar "$ros_cli" run rplidar_ros rplidar_node --ros-args \
    -p serial_port:=/dev/rplidar -p serial_baudrate:=256000 -p frame_id:=laser_link -p angle_compensate:=true
ensure_unit tony-course-camera "$ros_cli" launch realsense2_camera rs_launch.py \
    camera_namespace:=/ camera_name:=dock_camera enable_sync:=true enable_depth:=true align_depth.enable:=true \
    publish_tf:=false rgb_camera.color_profile:=640,480,15 depth_module.depth_profile:=640,480,15
ensure_unit tony-course-runtime-image-relay /usr/bin/python3 "$relay"
ensure_unit tony-course-gimbal "$ros_cli" run pan_tilt_driver PanTiltDriverNode --ros-args \
    -p port_name:=/dev/pan_tilt -p ID:=1 -p yaw_joint_name:=pan_tilt_yaw_joint \
    -p pitch_joint_name:=pan_tilt_pitch_joint -r /joint_states:=/camera_debug/gimbal_joint_states
