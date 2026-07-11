# Unity and PICO setup

## Scene hierarchy

A typical hierarchy is:

```text
PICO Video Seethrough XR Origin
└── Camera Offset
    ├── Main Camera
    ├── Left Controller
    └── Right Controller
PosePublisherObject
RosImageDisplayManager
Canvas
└── StatusText (optional)
```

## PosePublisher Inspector

Bind:

- `Head Transform`: PICO XR Origin / Camera Offset / Main Camera
- `Left Controller Transform`: left controller transform
- `Right Controller Transform`: right controller transform
- `Status Text TMP`: optional TextMeshProUGUI status label

Recommended initial values:

| Field | Value |
|---|---:|
| ROS Port | `10000` |
| Publish Frequency | `30` Hz |
| Frame ID | `robot_base` |
| Publish Head Always | enabled |
| Require Calibration For Controllers | enabled |
| Position Scale | `(1, 1, 1)` |
| Euler Rotation Correction | `(180, 0, 0)` initially; validate on hardware |

Do not copy the example controller offsets blindly to another robot. Measure and update them for the target robot coordinate system.

## RosImageDisplayManager Inspector

Recommended initial values:

| Field | Value |
|---|---:|
| Display Mode | `WorldLocked` |
| Quad Distance | `3.0` |
| Quad Offset X | `0.9` |
| Quad Offset Y | `-0.35` |
| Quad Scale | `0.4` |
| Fixed Aspect | `1.7778` |
| Image Opacity | `0.75` |
| Max Decode FPS | `15` |

For a 4:3 camera stream, set `Fixed Aspect` to `1.3333`.

## Android build checklist

1. Switch the build platform to Android.
2. Enable the PICO/OpenXR provider under XR Plug-in Management.
3. Set the package identifier.
4. Use the Android API level required by the selected PICO SDK.
5. Enable Internet permission when required by the selected player settings/SDK.
6. Ensure the headset and ROS computer are on mutually reachable networks.
7. Build a Development Build first so runtime logs remain available.

## Editor-only testing without a headset

Unity can compile and enter Play Mode without the PICO device, but XR controller transforms and button states will not represent real hardware unless an XR simulator is configured. For transport testing, enable `forcePublishLeft` and `forcePublishRight`, move placeholder transforms manually, and inspect ROS topics.
