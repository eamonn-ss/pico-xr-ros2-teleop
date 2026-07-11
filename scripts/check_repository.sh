#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
required=(
  "README.md"
  "UnityProject/Assets/PicoXRROS2/Runtime/Teleoperation/PosePublisher.cs"
  "UnityProject/Assets/PicoXRROS2/Runtime/CameraStream/RosImageDisplayManager.cs"
  "ros2_ws/src/beta_interface/msg/GripperPoseStamped.msg"
  "ros2_ws/src/pico_xr_ros2_bridge/launch/ros_tcp_endpoint.launch.py"
)
for path in "${required[@]}"; do
  test -f "$ROOT/$path" || { echo "Missing: $path" >&2; exit 1; }
done
python3 -m py_compile "$ROOT/ros2_ws/src/pico_xr_ros2_bridge/pico_xr_ros2_bridge/topic_monitor.py" \
  "$ROOT/ros2_ws/src/pico_xr_ros2_bridge/launch/ros_tcp_endpoint.launch.py"
echo "Repository structure and Python syntax checks passed."
