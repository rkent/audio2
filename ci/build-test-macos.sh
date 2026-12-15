#!/bin/bash
# Build and test audio2 in one of the macOS pixi environments in ci/, as the CI workflow does.
# Run it from the colcon workspace (the directory that holds src/), giving the environment:
#   src/audio2/ci/build-test-macos.sh macos-modern
# Fails if the build or any test fails.
set -euo pipefail

CI_DIR="$(cd "$(dirname "$0")" && pwd)"
ENVIRONMENT="${1:?give the environment, a directory in ci/, such as macos-modern}"
# Run again in the pixi environment. Not through pixi shell-hook, whose output also loads the
# environment's bash completions, which macOS's bash 3.2 cannot parse.
if [ -z "${PIXI_ENVIRONMENT_NAME:-}" ]; then
  exec pixi run --manifest-path "$CI_DIR/$ENVIRONMENT/pixi.toml" -- "$0" "$@"
fi

# ament_cmake_gtest compiles gtest_vendor's sources, but conda's clang searches the environment's
# include/ first, where the conda-forge gtest that RoboStack is built against has its headers, and
# the build fails. These preset ament's gtest search to use conda's gtest, through the shim.
# audio2_audio_common needs audio_common_msgs, which the pixi environments do not have
SKIP=(--packages-skip audio2_audio_common)
colcon build "${SKIP[@]}" --cmake-args -G Ninja \
  -DGTEST_FROM_SOURCE_FOUND=TRUE \
  "-DGTEST_FROM_SOURCE_BASE_DIR=$CI_DIR/gtest_conda" \
  "-DGTEST_FROM_SOURCE_INCLUDE_DIRS=$CONDA_PREFIX/include" \
  -DGTEST_FROM_SOURCE_LIBRARIES=gtest \
  -DGTEST_FROM_SOURCE_MAIN_LIBRARIES=gtest_main
# One package at a time: hosted macOS runners are small shared VMs, and tests that check real-time
# pacing miss their bounds there when other packages' tests run alongside
colcon test "${SKIP[@]}" --executor sequential
# Lists the failures, and exits non-zero if there are any
colcon test-result --verbose
