#!/usr/bin/env bash
# Private, unmodified upstream compatibility build; never changes /opt/ros.
set -euo pipefail
dependency_root="${TONY_TF2_COMPAT_ROOT:-$HOME/.cache/tony_slam/geometry2-0.25.20}"
mkdir -p "$dependency_root"
python3 - "$dependency_root" "$(dirname "$0")/../third_party" <<'PY'
import hashlib, pathlib, sys, tarfile
root = pathlib.Path(sys.argv[1])
archive = pathlib.Path(sys.argv[2]) / 'geometry2-0.25.20.tar.gz'
expected = '19e2b705e0df2b5a393e6f52e61f39a38c0d2c020c4c1196fa1479ed08f0215a'
if hashlib.sha256(archive.read_bytes()).hexdigest() != expected:
    raise SystemExit('geometry2 archive checksum mismatch')
if not (root / 'geometry2-0.25.20').exists():
    with tarfile.open(archive) as source:
        for member in source.getmembers():
            if not (root / member.name).resolve().is_relative_to(root.resolve()):
                raise SystemExit('Unsafe archive path')
        source.extractall(root)
PY
set +u
source /opt/ros/humble/setup.bash
set -u
colcon --log-base "$dependency_root/log" build \
  --base-paths "$dependency_root/geometry2-0.25.20" \
  --packages-select tf2 tf2_ros --packages-ignore tf2_msgs \
  --allow-overriding tf2 tf2_ros \
  --build-base "$dependency_root/build" --install-base "$dependency_root/install" \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
printf '\nFull course compatibility libraries: %s/install\n' "$dependency_root"
