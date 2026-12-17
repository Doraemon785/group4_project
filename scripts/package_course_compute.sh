#!/usr/bin/env bash
# The onboard build consumes only the course sources, maps, models and pinned inputs.
set -eo pipefail
temp=$(mktemp -d)
trap 'rm -r "$temp"' EXIT
bash scripts/prepare_course_packages.sh "$temp/packages"
mapfile -t programs < <(awk '/^  scripts\// {print $1}' CMakeLists.txt)
tar --sort=name --mtime=@0 --owner=0 --group=0 --exclude='__pycache__' \
    --exclude='*.pyc' --exclude='*.swp' --exclude='*~' -czf "$1" \
    CMakeLists.txt package.xml *_plugin.xml *_plugins.xml src cmake/strict_smac \
    tony_slam_arm tony_slam_traffic config launch maps meshes urdf gazebo rviz \
    README.md Docs/arm_real/README.md model_manifest.json \
    third_party/{nav2_smac_planner-1.1.20-1,geometry2-0.25.20}.tar.gz \
    scripts/prepare_course_tf2.sh scripts/course_dds.py scripts/real_course_startup_check.py \
    hardware/tony_course_robot/{onboard_course,install_dependencies}.sh "${programs[@]}" \
    -C "$temp" packages
