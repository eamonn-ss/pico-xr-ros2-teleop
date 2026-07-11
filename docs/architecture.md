# Architecture

```text
PICO headset/controllers
        │ Unity Transform + XR Input
        ▼
PosePublisher
        │ ROS TCP Connector
        ▼
ros_tcp_endpoint ──► ROS 2 topics ──► safety/controller node ──► robot

ROS 2 compressed camera topic
        │ ROS TCP Connector
        ▼
RosImageDisplayManager
        │ JPEG/PNG decode
        ▼
Runtime Quad in PICO MR scene
```

## Coordinate conversion

The project maps Unity coordinates to robot coordinates as follows:

```text
robot_x = unity_z
robot_y = -unity_x
robot_z = unity_y
```

This maps Unity forward to robot forward, Unity left to robot left, and Unity up to robot up. Rotation is converted by transforming Unity forward/up vectors and rebuilding a quaternion in the target basis.

## Calibration model

At calibration time, the current headset and controller transforms are stored. Subsequent positions are computed as transformed displacement from that stored pose plus the configured robot offset. Subsequent rotations are relative to the stored calibration rotation.

## Safety boundary

This Unity client is an input device, not a safety controller. The ROS 2 robot-command layer should enforce:

- valid workspace bounds;
- maximum Cartesian velocity and acceleration;
- command timeout/dead-man behavior;
- collision and singularity handling;
- gripper command validation;
- emergency-stop integration.
