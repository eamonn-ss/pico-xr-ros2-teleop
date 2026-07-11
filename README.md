# PICO XR ROS2 Teleop

A Unity + ROS 2 reference project for publishing PICO headset/controller poses, transmitting gripper state, and displaying a ROS compressed camera stream inside a PICO MR/XR scene.

## Features

- Publishes headset pose as `geometry_msgs/msg/PoseStamped`.
- Publishes left/right controller pose and gripper state as `beta_interface/msg/GripperPoseStamped`.
- Converts Unity XR axes (`X right, Y up, Z forward`) to robot axes (`X forward, Y left, Z up`).
- Supports controller calibration and configurable robot-space offsets.
- Subscribes to `sensor_msgs/msg/CompressedImage` and renders the stream on a runtime Quad.
- Provides Head Locked, World Locked, and Soft Follow display modes.
- Includes a ROS 2 custom interface package, endpoint launch file, topic monitor, repository checks, and setup documentation.

## Repository layout

```text
pico-xr-ros2-teleop/
├── UnityProject/
│   ├── Assets/PicoXRROS2/
│   │   ├── Runtime/Teleoperation/PosePublisher.cs
│   │   ├── Runtime/CameraStream/RosImageDisplayManager.cs
│   │   └── Runtime/RosMessages/BetaInterface/msg/GripperPoseStampedMsg.cs
│   ├── Packages/manifest.json
│   └── ProjectSettings/ProjectVersion.txt
├── ros2_ws/src/
│   ├── beta_interface/
│   └── pico_xr_ros2_bridge/
├── docs/
├── scripts/
└── .github/workflows/
```

## Requirements

### Unity/PICO side

- Unity 2022.3 LTS is the baseline used by this repository template.
- Android Build Support installed through Unity Hub.
- PICO Unity Integration SDK or PICO OpenXR SDK imported separately.
- Unity ROS TCP Connector.
- TextMeshPro.
- A configured XR Origin containing a Main Camera and left/right controller transforms.

The PICO SDK itself is not redistributed in this repository. Import the SDK version appropriate for your headset and Unity version.

### ROS 2 side

- Ubuntu 22.04.
- ROS 2 Humble.
- `colcon` and standard ROS build tools.
- Unity Robotics `ros_tcp_endpoint` ROS 2 package available in the workspace or installed environment.

## Quick start

### 1. Build the ROS 2 workspace

```bash
cd pico-xr-ros2-teleop
./scripts/build_ros2.sh
source ros2_ws/install/setup.bash
```

If `ros_tcp_endpoint` is not already available, clone the ROS TCP Endpoint package into `ros2_ws/src` before building.

### 2. Start the endpoint

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch pico_xr_ros2_bridge ros_tcp_endpoint.launch.py tcp_ip:=0.0.0.0 tcp_port:=10000
```

Open TCP port `10000` on the ROS computer and ensure the PICO headset can reach that computer over the network.

### 3. Open the Unity project

Open `UnityProject` in Unity Hub. Then:

1. Import and configure the PICO SDK.
2. Configure XR Plug-in Management for Android.
3. Confirm the ROS TCP Connector package resolves correctly.
4. Create or open the PICO XR scene.
5. Add an empty GameObject named `PosePublisherObject` and attach `PosePublisher`.
6. Bind the Main Camera, Left Controller, and Right Controller transforms.
7. Set the ROS computer IP and port.
8. Add another empty GameObject named `RosImageDisplayManager` and attach `RosImageDisplayManager`.
9. Bind the PICO Main Camera and set the compressed image topic.

Detailed Inspector settings are provided in [docs/unity-setup.md](docs/unity-setup.md).

### 4. Regenerate the custom Unity message when needed

The generated C# message is included so the project structure is self-contained. When the ROS message definition changes, regenerate it from:

```text
ros2_ws/src/beta_interface/msg/GripperPoseStamped.msg
```

Use Unity's `Robotics > ROS Settings > Generate ROS Messages` workflow and replace the generated file under:

```text
UnityProject/Assets/PicoXRROS2/Runtime/RosMessages/BetaInterface/msg/
```

### 5. Verify topics

```bash
source ros2_ws/install/setup.bash
ros2 run pico_xr_ros2_bridge topic_monitor
```

Or inspect individual topics:

```bash
ros2 topic echo /head_pose
ros2 topic echo /left_pose
ros2 topic echo /right_pose
```

## Default controls

| Action | Input |
|---|---|
| Calibrate headset and controllers | Left controller Menu button |
| Toggle left pose publishing | Left controller Primary button |
| Toggle right pose publishing | Right controller Primary button |
| Close/open gripper state | Hold/release corresponding Grip button |

## Default topics

| Topic | ROS type | Direction |
|---|---|---|
| `/head_pose` | `geometry_msgs/msg/PoseStamped` | Unity → ROS 2 |
| `/left_pose` | `beta_interface/msg/GripperPoseStamped` | Unity → ROS 2 |
| `/right_pose` | `beta_interface/msg/GripperPoseStamped` | Unity → ROS 2 |
| `/camera/head/head_camera/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | ROS 2 → Unity |

## Important implementation notes

- The controller pose is relative to the calibration pose after calibration.
- `leftRobotOffset` and `rightRobotOffset` define each controller's robot-space origin at calibration time.
- `eulerRotationCorrection` is an additional tool-orientation correction and must be validated against the real robot.
- `PlayerPrefs["SavedIP"]` is shared by both Unity components.
- The image component stores only the latest received compressed frame, preventing a growing decode backlog.
- The current project does not send robot commands directly. A ROS-side safety/controller node should validate workspace limits, velocity, acceleration, command freshness, and emergency-stop state before commanding hardware.

## Validation

Run the repository checks:

```bash
./scripts/check_repository.sh
```

The script validates required files and Python syntax. Unity compilation still requires opening the project with its Unity/PICO dependencies installed.

## Known limitations

- PICO SDK packages and scene assets are not redistributable here and must be imported locally.
- The included `ProjectSettings` are intentionally minimal; headset-specific Android settings must be configured in Unity.
- The custom message uses the package name `beta_interface` for compatibility with the supplied source. Rename it only if both ROS 2 and generated Unity message namespaces are changed together.
- A physical PICO device is required to validate controller button mappings and final Android runtime behavior.

## License

MIT. See [LICENSE](LICENSE).
