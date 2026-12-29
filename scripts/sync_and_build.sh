#!/bin/bash
# 本机: 同步代码到 Jetson 和 Ubuntu 并编译
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
SRC_DIR="$PROJECT_DIR/src"

SCRIPTS_DIR="$PROJECT_DIR/scripts"

# Keep the native PCL and MoveIt builds within the target's memory budget.
# Preserve the remote colcon exit code even when only printing the final lines.
build_remote_workspace() {
    ssh "$1" bash -se -o pipefail <<'REMOTE'
cd ~/Project/rebotarm-ros2-stack
source /opt/ros/humble/setup.bash
python3 src/plugin/microros_stm32h723_bridge/scripts/prepare_identification_build.py --archive
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential 2>&1 | tail -n 30
REMOTE
}

echo "=== Syncing to Jetson ==="
rsync -avz --delete "$SRC_DIR/" damiao:~/Project/rebotarm-ros2-stack/src/
rsync -avz --delete "$SCRIPTS_DIR/" damiao:~/Project/rebotarm-ros2-stack/scripts/
build_remote_workspace damiao

echo ""
echo "=== Syncing to Ubuntu ==="
rsync -avz --delete "$SRC_DIR/" ubuntu:~/Project/rebotarm-ros2-stack/src/
rsync -avz --delete "$SCRIPTS_DIR/" ubuntu:~/Project/rebotarm-ros2-stack/scripts/
build_remote_workspace ubuntu

echo ""
echo "=== Done ==="
