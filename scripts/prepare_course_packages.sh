#!/usr/bin/env bash
# ROS packages missing or older on the Jammy OEM image. Extract into the
# compute release only, without upgrading the vendor's ROS installation.
set -eo pipefail
cache="${XDG_CACHE_HOME:-$HOME/.cache}/tony_slam/course-debs"
mkdir -p "$cache" "$1"
dest=$(realpath "$1")
cd "$cache"
if [[ "$2" == view ]]; then
    packages=(ros-humble-compressed-image-transport)
else
    packages=(ros-humble-{diagnostic-updater,image-geometry,laser-filters,smclib})
fi
for pkg in "${packages[@]}"; do
    version=$(LC_ALL=C apt-cache policy "$pkg" | LC_ALL=C awk '/Candidate:/ {print $2}')
    [[ -n "$version" && "$version" != '(none)' ]] || { echo "缺少 ROS 软件源中的 $pkg" >&2; exit 1; }
    filename="${pkg}_${version}_$(dpkg --print-architecture).deb"
    digest=$(apt-cache show "$pkg=$version" | awk '/^SHA256:/ {print $2;exit}')
    [[ -n "$digest" ]]
    if ! echo "$digest  $filename" | sha256sum --check --status; then
        apt-get download "$pkg=$version"
        echo "$digest  $filename" | sha256sum --check --status
    fi
    cp "$filename" "$dest/$pkg.deb"
done
