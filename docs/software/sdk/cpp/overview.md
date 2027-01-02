---
layout: doc
outline: deep
---

# RBQ SDK — C/C++ Overview

The **RBQ C++ SDK** (`rbq_sdk/cpp/`) is a library built on **Eclipse Cyclone DDS** that lets external applications communicate with the on-robot software stack over a network.  
It wraps DDS participants, topics, and generated IDL message types, and provides helpers for low-level joint control, learned RL policies, timing utilities, and optional RT threads.

## SDK layout

| Area | What it contains |
|------|-----------------|
| **DDS I/O** | `rbq_sdk/cpp/rbq_sdk_cpp/include/dds/Publisher.hpp`, `Subscriber.hpp` — CycloneDDS-CXX typed reader/writer templates |
| **High-level client** | `rbq_sdk/cpp/rbq_sdk_cpp/include/dds/SportClient.hpp` — RPC wrapper for the Network service (Damp, Move, SwitchGait, …) |
| **IDL messages** | `rbq_sdk/cpp/rbq_sdk_cpp/idl/rbq/`, `idl/ros2/`, `idl/go2/` — generated C++ types used on every topic |
| **Control helpers** | `JointControl`, `Policy`/`PolicyParams` (ONNX), `Filter`, `Timer`, `Thread` (optional RT) |

## Requirements

| Item | Minimum |
|------|---------|
| OS | Ubuntu 22.04 (x86_64) |
| CMake | ≥ 3.22 |
| C++ standard | C++17 |
| CycloneDDS | Downloaded and installed system-wide by `build_dds.bash` (first-time bootstrap below) |

## Build and install

From `rbq_sdk/cpp/rbq_sdk_cpp/`:

```bash
# 1. Download, build and install CycloneDDS system-wide (first time only)
sudo bash scripts/build_dds.bash

# 2. Configure, build, and install
sudo bash scripts/build.bash
```

The install tree adds `include/rbq_sdk/` and the generated IDL headers to `CMAKE_PREFIX_PATH`.

## Next {#next}

- [DDS Basics](/software/sdk/cpp/dds) — initialize DDS, publish and subscribe.
- [SportClient API](/software/sdk/cpp/sport-client-api) · [ArmClient API](/software/sdk/cpp/arm-client) · [ParamClient API](/software/sdk/cpp/param-client) — the request/response clients.

## Example programs

| Example | What it demonstrates |
|---------|---------------------|
| [Sport Client](/software/sdk/cpp/sport-client) | Terminal CLI for all SportClient commands |
| [Sport Client (Joystick)](/software/sdk/cpp/sport-client-joy) | Gamepad + SportClient — full button mapping |
| [High Level Command](/software/sdk/cpp/high-level) | 50 Hz HighLevelCommand publisher with joystick velocity |
| [Low Level (RL Policy)](/software/sdk/cpp/low-level) | Joint-level control + ONNX policy runner |
| [Target Go](/software/sdk/cpp/target-go) | One-shot walk-to-pose command publisher |
| [Bottom LED](/software/sdk/cpp/led-bottom) | Set the bottom status LEDs and print the reported state |
| [External CAN port](/software/sdk/cpp/can-port) | Send a frame on the external CAN port and print the frames the bus sends |
| [Wheel Control](/software/sdk/cpp/wheel) | Spin the wheels of an RBQ wheel robot (wheel joints only) |
| [Arm Control](/software/sdk/cpp/arm) | RBA-1 arm: state, task-space commands (`ArmClient`), joint-level control |
| [Settings & Actions](/software/sdk/cpp/param-client#examples) | Robot information, trip counters, sound, recording and obstacle settings by name (`ParamClient`) |
| [Image Echo](/software/sdk/cpp/image-echo) | Read-only camera stream diagnostic (rate, size, format) |

## Related documentation

- [Concept — architecture overview](/software/concept)
- [Developer Setup](/guides/level-0/developers-guide)
- [ROS2 SDK](/software/sdk/ros/overview)
