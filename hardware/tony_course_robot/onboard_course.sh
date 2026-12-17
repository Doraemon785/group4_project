#!/usr/bin/env bash
# Run in an immutable compute release on the robot. Hardware has its own lifecycle.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")/../.."
root=$PWD
unit=tony-course-compute.service
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=129 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/compute-dds.xml"
if [[ "$1" != build ]]; then
    python3 scripts/course_dds.py "$HOME/tony_course_real/current/runtime/dds.xml" "$FASTRTPS_DEFAULT_PROFILES_FILE"
fi
prefix="$root/vendor/opt/ros/humble"
export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH" CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$prefix/lib:$LD_LIBRARY_PATH" PYTHONPATH="$prefix/local/lib/python3.10/dist-packages:$PYTHONPATH"

if [[ "$1" == build ]]; then
    exec 7>.build.lock
    flock 7
    if [[ ! -e .built ]]; then
        bash hardware/tony_course_robot/install_dependencies.sh compute
        for pkg in packages/*.deb; do
            [[ $(dpkg-deb -f "$pkg" Architecture) == "$(dpkg --print-architecture)" ]]
            dpkg-deb -x "$pkg" vendor
        done
        if grep -Eq '<version>0\.25\.(21|22|23)</version>' /opt/ros/humble/share/tf2/package.xml; then
            bash scripts/prepare_course_tf2.sh
        fi
        export MAKEFLAGS=-j3 CMAKE_BUILD_PARALLEL_LEVEL=3
        nice -n 8 colcon build --paths . --cmake-args -DBUILD_TESTING=OFF -DTONY_REAL_ONLY=ON -DTONY_ONBOARD=ON
    fi
fi
source install/local_setup.bash
check() { python3 scripts/real_course_startup_check.py "$@"; }
case "$1" in
    build)
        python3 - <<'PY'
import runpy
import sys
from pathlib import Path
from tony_slam_arm.dependencies import course_tf_environment
course_tf_environment()
# Match Python's sibling-module search path when ROS runs an installed script.
programs = Path('install/tony_slam/lib/tony_slam').resolve()
sys.path.insert(0, str(programs))
for name in ('traffic_session_manager', 'full_course_mission', 'course_rgbd', 'course_manipulation',
             'course_camera_transport', 'course_robot_state', 'slam_scan_filter', 'course_gimbal',
             'traffic_velocity_gate', 'traffic_supervisor', 'front_marker_detector', 'arm_sparse_jtc'):
    runpy.run_path(str(programs / f'{name}.py'))
PY
        for so in install/tony_slam/lib/libtony_*.so "$prefix"/lib/liblaser*.so; do
            if ldd -r "$so" 2>&1 | grep -E 'not found|undefined symbol'; then
                echo "无法加载 $so" >&2
                exit 1
            fi
        done
        touch .built
        ;;
    run)
        # The manager owns the child process group and handles resets on this host.
        exec "$root/install/tony_slam/lib/tony_slam/traffic_session_manager.py" --ros-args \
            -p topology:=true -p full_course:=true -p real:=true -p gui:=false \
            -p rviz:=false -p map_view:=false -p use_surveyed_field:=true \
            -p enable_motion:=true -p arm_execution:=sparse_jtc -p autostart_mission:=false
        ;;
    start)
        test -f .built
        exec 8>"$HOME/tony_course_real/compute.lock"
        flock -n 8 || exit 1
        check --preflight
        check --sensors
        if systemctl --user is-active --quiet "$unit"; then
            pid=$(systemctl --user show -p MainPID --value "$unit")
            if [[ "$(readlink -f "/proc/$pid/cwd")" == "$root" ]]; then
                check
                exit
            fi
            check --require-idle
            systemctl --user stop "$unit"
        fi
        check --unowned
        systemd-run --user --collect --unit="$unit" --property=KillMode=mixed \
            --property=KillSignal=SIGINT --property=TimeoutStopSec=25 \
            /bin/bash "$root/hardware/tony_course_robot/onboard_course.sh" run
        check
        ;;
    *) exit 2 ;;
esac
