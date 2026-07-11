#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT/ros2_ws"
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
colcon build --symlink-install
printf '\nBuild complete. Run: source %s/ros2_ws/install/setup.bash\n' "$ROOT"
