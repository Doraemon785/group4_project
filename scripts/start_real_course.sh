#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
robot="${TONY_ROBOT_SSH:-tony@192.168.1.129}"
mode=start
supported=no
while (( $# )); do
    case "$1" in
        --supported) supported=yes ;;
        --prepare-only) mode=prepare ;;
        --deploy-only) mode=deploy ;;
        --view-only) mode=view ;;
        -h|--help)
            echo '用法: bash scripts/start_real_course.sh [--supported] [--prepare-only | --deploy-only | --view-only]'
            echo '冷启动请先托稳机械臂、清空云台范围，再加 --supported。不会自动开始课程。'
            echo '--prepare-only 本机打包。--deploy-only 安装和编译车端服务，不启动。--view-only 只重新打开 RViz。'
            echo '环境覆盖: TONY_ROBOT_SSH, TONY_LOCAL_IP, TONY_DDS_PROFILE, TONY_JOBS, TONY_NO_APT=1'
            exit 0 ;;
        *) echo "未知参数 $1" >&2; exit 2 ;;
    esac
    shift
done

cd "$root"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/tony-course-start-$UID.lock"
flock -n 9 || { echo '已有一键启动正在执行。' >&2; exit 1; }

start_view() {
    test -f install/course/tony_slam/share/tony_slam/launch/real_course_view.launch.py
    test -s build/real-runtime/view-dds.xml
    if systemctl --user is-active --quiet tony-course-view; then
        systemctl --user stop tony-course-view
    fi
    systemd-run --user --collect --unit=tony-course-view \
        --setenv="DISPLAY=${DISPLAY:-}" --setenv="WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-}" \
        --setenv="XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}" \
        --property=KillSignal=SIGINT /bin/bash "$root/scripts/real_course_view.sh"
}
if [[ "$mode" == start || "$mode" == view ]]; then
    [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] || { echo '请在工作站桌面终端中启动 RViz' >&2; exit 1; }
fi
if [[ "$mode" == view ]]; then
    start_view
    exit
fi

source scripts/prepare_real_course.sh
bundle="$root/build/real-course.tar.gz"
compute="$root/build/real-compute.tar.gz"
bash scripts/package_real_course.sh "$bundle"
bash scripts/package_course_compute.sh "$compute"
digest="$(sha256sum "$bundle" | cut -d" " -f1)"
core_digest="$(sha256sum "$compute" | cut -d" " -f1)"
dest="tony_course_real/releases/${digest:0:20}"
core="tony_course_real/compute/${core_digest:0:20}"
echo "真机驱动包 $dest，车载课程包 $core"
[[ "$mode" != prepare ]] || exit 0
if [[ "$mode" == start ]]; then
    if pgrep -u "$UID" -f 'traffic_session_manager[.]py .*real:=true' >/dev/null; then
        echo '工作站旧版真机课程仍在运行，请先停止该实例，避免双控制器。' >&2
        exit 1
    fi
fi

socket_dir="$(mktemp -d)"
remote=(ssh -o ConnectTimeout=6 -o ControlMaster=auto -o ControlPersist=180 -S "$socket_dir/session")
trap 'ssh -S "$socket_dir/session" -O exit -- "$robot" 2>/dev/null || true; rmdir "$socket_dir"' EXIT
upload() {
    local archive=$1 target=$2 checksum=$3
    "${remote[@]}" -T -- "$robot" "set -e
    mkdir -p $target
    cd $target
    exec 7>.upload.lock
    flock 7
    if test -e .received; then
        cat >/dev/null
    else
        cat > .bundle
        echo '$checksum  .bundle' | sha256sum -c -
        tar xzf .bundle
        rm .bundle
        touch .received
    fi" < "$archive"
}
upload "$bundle" "$dest" "$digest"
upload "$compute" "$core" "$core_digest"
apt_flag=0
[[ ${TONY_NO_APT:-0} != 1 ]] || apt_flag=1
# An already held arm must not be power-cycled for a compute-only update.
"${remote[@]}" -t -- "$robot" "set -e
cd $dest
if test -f ../../current/.built && (find hardware runtime scripts arm-env.sh -type f ! -name install_dependencies.sh ! -name install_release.sh -exec sha256sum {} + | (cd ../../current && sha256sum -c --quiet -)); then
    echo '驱动运行文件一致，沿用已安装版本。'
else
    TONY_NO_APT=$apt_flag bash hardware/tony_course_robot/install_release.sh
fi
cd \"\$HOME/$core\"
TONY_NO_APT=$apt_flag bash hardware/tony_course_robot/onboard_course.sh build"
[[ "$mode" != deploy ]] || exit 0

# Migrate the existing workstation preference once. Subsequent resets read the robot's file.
pref="${XDG_CONFIG_HOME:-$HOME/.config}/tony_slam/lidar_mark_range"
if [[ -s "$pref" ]]; then
    "${remote[@]}" -T -- "$robot" 'mkdir -p ~/.config/tony_slam; file=~/.config/tony_slam/lidar_mark_range; if ! test -e "$file"; then cat > "$file"; fi' < "$pref"
fi
"${remote[@]}" -T -- "$robot" "set -e
cd tony_course_real/current
bash hardware/tony_course_robot/startup_hardware.sh $supported
cd \"\$HOME/$core\"
bash hardware/tony_course_robot/onboard_course.sh start"
start_view
