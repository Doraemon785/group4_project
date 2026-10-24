#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
build_id="$(git -C "$workspace_dir" rev-parse --short=12 HEAD)"
# A fresh terminal keeps environment paths from previous checkouts out.
set +u
source /opt/ros/humble/setup.bash
set -u
cd "$workspace_dir"
colcon --log-base "$workspace_dir/log/$build_id" build \
  --base-paths "$workspace_dir" --packages-select tony_slam \
  --build-base "$workspace_dir/build/$build_id" \
  --install-base "$workspace_dir/install/$build_id" "$@"
printf '\nSource this version with:\nsource %q\n' "$workspace_dir/install/$build_id/setup.bash"
