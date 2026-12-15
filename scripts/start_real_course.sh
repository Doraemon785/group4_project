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
        -h|--help)
            echo '用法: bash scripts/start_real_course.sh [--supported] [--prepare-only | --deploy-only]'
            echo '冷启动请先托稳机械臂、清空云台范围，再加 --supported。不会自动开始课程。'
            echo '--prepare-only 仅本机构建和打包。--deploy-only 另安装机器人服务，不启动。'
            echo '环境覆盖: TONY_ROBOT_SSH, TONY_LOCAL_IP, TONY_DDS_PROFILE, TONY_JOBS, TONY_NO_APT=1'
            exit 0 ;;
        *) echo "未知参数 $1" >&2; exit 2 ;;
    esac
    shift
done

cd "$root"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/tony-course-start-$UID.lock"
flock -n 9 || { echo '已有一键启动正在执行。' >&2; exit 1; }

source scripts/prepare_real_course.sh
bundle="$root/build/real-course.tar.gz"
bash scripts/package_real_course.sh "$bundle"
digest="$(sha256sum "$bundle" | cut -d" " -f1)"
version="${digest:0:20}"
echo "真机部署包 $version"
[[ "$mode" != prepare ]] || exit 0
if [[ "$mode" == start ]]; then
    [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] || { echo '请在工作站桌面终端中启动 RViz' >&2; exit 1; }
    python3 scripts/real_course_startup_check.py --preflight
fi

socket_dir="$(mktemp -d)"
remote=(ssh -o ConnectTimeout=6 -o ControlMaster=auto -o ControlPersist=60 -S "$socket_dir/session")
trap 'ssh -S "$socket_dir/session" -O exit -- "$robot" 2>/dev/null || true; rm -f "$socket_dir/session"; rmdir "$socket_dir"' EXIT
dest="tony_course_real/releases/$version"
# Verify the entire archive before extracting or switching the current release.
"${remote[@]}" -T -- "$robot" "set -e
mkdir -p $dest
cd $dest
exec 7>.upload.lock
flock 7
if test -e .received; then
    cat >/dev/null
else
    cat > .bundle
    echo '$digest  .bundle' | sha256sum -c -
    tar xzf .bundle
    rm .bundle
    touch .received
fi" < "$bundle"
apt_flag=0
[[ ${TONY_NO_APT:-0} != 1 ]] || apt_flag=1
"${remote[@]}" -t -- "$robot" "cd $dest && TONY_NO_APT=$apt_flag bash hardware/tony_course_robot/install_release.sh"
[[ "$mode" != deploy ]] || exit 0
"${remote[@]}" -T -- "$robot" "cd $dest && bash hardware/tony_course_robot/startup_hardware.sh $supported"
python3 scripts/real_course_startup_check.py
