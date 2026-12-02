#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
robot="${TONY_ROBOT_SSH:-tony@192.168.1.129}"
install_dir="${TONY_COURSE_INSTALL:-$root/install/field_scene}"
dds="${TONY_DDS_PROFILE:-$root/artifacts/arm_deploy_15c1f43/runtime/dds.xml}"
supported=no
while (( $# )); do
    case "$1" in
        --supported) supported=yes ;;
        -h|--help)
            echo '用法: bash scripts/start_real_course.sh [--supported]'
            echo '冷启动请先托稳机械臂、清空云台范围，再加 --supported。不会自动开始课程。'
            echo '环境覆盖: TONY_ROBOT_SSH, TONY_COURSE_INSTALL, TONY_DDS_PROFILE, TONY_ARM_OVERLAY, TONY_CAMERA_OVERLAY'
            exit 0 ;;
        *) echo "未知参数 $1" >&2; exit 2 ;;
    esac
    shift
done

arm_overlay="${TONY_ARM_OVERLAY:-$root/artifacts/arm_stop_refactor_20261103/install}/local_setup.bash"
camera_overlay="${TONY_CAMERA_OVERLAY:-$root/artifacts/course_camera_debug/vendor/install}/local_setup.bash"
for file in /opt/ros/humble/setup.bash "$arm_overlay" "$camera_overlay" "$install_dir/local_setup.bash" "$dds"; do
    [[ -r "$file" ]] || { echo "缺少工作站运行文件 $file" >&2; exit 1; }
done
source /opt/ros/humble/setup.bash
source "$arm_overlay"
source "$camera_overlay"
source "$install_dir/local_setup.bash"
export ROS_DOMAIN_ID=129 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$dds"
cd "$root"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/tony-course-start-$UID.lock"
flock -n 9 || { echo '已有一键启动正在执行。' >&2; exit 1; }

python3 scripts/real_course_startup_check.py --preflight
hardware="$root/hardware/tony_course_robot"
# Send the version in this checkout. SSH uses keys or the terminal's password prompt.
{
    printf 'run_arm_startup() { python3 - "$@" <<\x27TONY_ARM_PY\x27\n'
    cat "$hardware/startup_arm.py"
    printf 'TONY_ARM_PY\n}\n'
    cat "$hardware/startup_hardware.sh"
} | ssh -o ConnectTimeout=5 -T -- "$robot" "bash -s -- $supported"
python3 scripts/real_course_startup_check.py
