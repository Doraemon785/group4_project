#!/usr/bin/env bash
# Only sources and freshly generated inputs, no credentials, logs or binaries.
set -eo pipefail
h=hardware/tony_course_robot
tar --sort=name --mtime=@0 --owner=0 --group=0 --exclude='__pycache__' \
    --exclude='*.pyc' --exclude='tests' --exclude='build' --exclude='install' --exclude='log' \
    -czf "$1" hardware/tony_arm_control/{CMakeLists.txt,package.xml,arm_hardware.xml,src,launch,scripts,config} \
    "$h"/{units,tony-course-native-drive.service,tony-arm-moveit-direct-backend.service.d,create3_bridge.yaml} \
    "$h"/{camera_relay.py,startup_arm.py,startup_hardware.sh,install_dependencies.sh,install_release.sh} \
    scripts/{course_native_drive,measure_base_turn}.py \
    -C "$h" arm-env.sh -C "$PWD/build/real-runtime" --transform='s|^\(controllers.yaml\|real_robot.urdf\|dds.xml\)$|runtime/\1|' \
    controllers.yaml real_robot.urdf dds.xml
