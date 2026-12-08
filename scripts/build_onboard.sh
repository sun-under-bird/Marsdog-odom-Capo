#!/usr/bin/env bash
set -eo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"

cd "$repo"
exec colcon --log-base .runtime/log build --executor sequential \
  --build-base .runtime/build --install-base .runtime/install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
