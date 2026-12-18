#!/usr/bin/env bash
# Add the pinned upstream source packages as Git submodules (see VENDORED.md).
# Safe to run again, and in a clone made without --recurse-submodules.
set -euo pipefail
cd "$(dirname "$0")"

if ! git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git init -b main
fi

add_pinned() {
  local url=$1 path=$2 commit=$3
  if git ls-files --error-unmatch "$path" >/dev/null 2>&1; then
    git submodule update --init "$path"
  elif [ ! -e "$path/.git" ]; then
    git submodule add "$url" "$path"
  fi
  git -C "$path" fetch --quiet origin "$commit" 2>/dev/null || git -C "$path" fetch --quiet origin
  git -C "$path" checkout --quiet "$commit"
  git add "$path"
  echo "$path -> $(git -C "$path" rev-parse --short HEAD)"
}

add_pinned https://github.com/PickNikRobotics/pick_ik.git src/pick_ik f47bd8fbfa3c78d4236131a0577d9ec7346f77a9
add_pinned https://github.com/ros-physical-ai/feetech_ros2_driver.git src/feetech_ros2_driver 18aed7fb26d3e2b4c0b47762f39d8698b7032422

echo "Pinned sources are ready."
