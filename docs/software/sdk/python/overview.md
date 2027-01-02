---
layout: doc
outline: deep
---

# RBQ SDK — Python Overview

The **RBQ Python SDK** (`rbq_sdk/python/`) is a Python package (`rbq_sdk_py`) that wraps the same CycloneDDS infrastructure as the C++ SDK, exposing **SportClient** API and DDS channel utilities in pure Python.

## Package layout

```
rbq_sdk/python/
├── rbq_sdk_py/
│   ├── core/
│   │   └── channel.py          # ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
│   ├── idl/                    # Message types — rbq_sdk_py.idl.<package>.msg.dds_ (RobotStatus_, BatteryState_, Imu_, …)
│   └── sport/
│       ├── sport_client.py     # SportClient — Python binding to the Network service
│       └── sport_api.py        # ID_DEFAULT_MODE, ID_RUNNING_MODE, ID_CLIMB_MODE constants
└── example/
    ├── sport/
    │   ├── rbq_sport_client.py      # Terminal CLI for SportClient commands
    │   ├── rbq_sport_client_joy.py  # Joystick-driven SportClient
    │   ├── rbq_high_level.py        # High-level command example
    │   ├── rbq_low_level.py         # Low-level command example
    │   ├── rbq_target_go.py         # Target-go navigation example
    │   ├── rbq_led_bottom.py        # Bottom LED example
    │   └── rbq_can_port.py          # External CAN port example
    ├── front_camera/
    │   ├── capture_image.py         # Grab one front-camera frame to img.jpg
    │   ├── camera_opencv.py         # Show the front-camera stream with OpenCV
    │   └── depth_color.py           # Depth + color together, paired by time
    ├── video/
    │   └── webrtc_viewer.py         # Receive camera video over WebRTC (aiortc, extra install)
    └── idl/
        └── _rbq_idl.py             # Generated Python IDL bindings
```

> **Note — examples**: `rbq_high_level.py`, `rbq_low_level.py`, `rbq_target_go.py`, `rbq_led_bottom.py`, `rbq_can_port.py`, `rbq_sport_client.py`, and `rbq_sport_client_joy.py` are all available under `example/sport/`.

## Requirements

| Item | Minimum |
|------|---------|
| OS | Ubuntu 22.04 or 24.04 |
| Python | 3.10 – 3.13 (3.14 and later: not yet, the CycloneDDS binding has no package for them) |
| CycloneDDS Python binding | Installed via `rbq_sdk/python/pyproject.toml` |

## Install

```bash
cd rbq_sdk/python
pip install -e .
```

## Next {#next}

- [DDS Basics](/software/sdk/python/dds) — initialize DDS, publish and subscribe.
- [SportClient API](/software/sdk/python/sport-client-api) · [ArmClient API](/software/sdk/python/arm-client) · [ParamClient API](/software/sdk/python/param-client) — the request/response clients.

## Example programs

| Example | What it demonstrates |
|---------|---------------------|
| [Sport Client (Python)](/software/sdk/python/sport-client) | Terminal CLI for all SportClient commands |
| [Sport Client Joystick (Python)](/software/sdk/python/sport-client-joy) | Gamepad-driven SportClient with full button mapping |
| [High Level Command (Python)](/software/sdk/python/high-level) | 50 Hz HighLevelCommand publisher with joystick velocity |
| [Low Level (RL Policy) (Python)](/software/sdk/python/low-level) | Joint-level control + ONNX policy runner |
| [Target Go (Python)](/software/sdk/python/target-go) | One-shot walk-to-pose command publisher |
| [Bottom LED (Python)](/software/sdk/python/led-bottom) | Set the bottom status LEDs and print the reported state |
| [External CAN port (Python)](/software/sdk/python/can-port) | Send a frame on the external CAN port and print the frames the bus sends |
| [Wheel Control (Python)](/software/sdk/python/wheel) | Spin the wheels of an RBQ wheel robot (wheel joints only) |
| [Arm Control (Python)](/software/sdk/python/arm) | RBA-1 arm: state, task-space commands (`ArmClient`), joint-level control |
| [Settings & Actions (Python)](/software/sdk/python/param-client#examples) | Robot information, trip counters, sound, recording and obstacle settings by name (`ParamClient`) |

## Related documentation

- [C++ SDK Overview](/software/sdk/cpp/overview) — equivalent C++ implementation
- [ROS2 SDK](/software/sdk/ros/overview) — ROS 2 interface
