---
layout: doc
outline: deep
---

# RBQ ROS2 SDK — Quick Start

Connect ROS 2 Humble to the RBQ and make it walk, in 4 steps. There is **no driver node to run** — the robot's
software speaks ROS 2-compatible DDS directly.

## 1. Install ROS 2 and build the SDK {#install}

```bash
git clone https://github.com/RainbowRobotics/RBQ.git
cd RBQ

# ROS 2 Humble and CycloneDDS (first time) — https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
sudo apt update && sudo apt install -y ros-humble-desktop \
    python3-colcon-common-extensions python3-rosdep \
    ros-humble-rmw-cyclonedds-cpp ros-humble-cyclonedds
sudo rosdep init && rosdep update
source /opt/ros/humble/setup.bash

# Build the SDK workspace
cd rbq_sdk/ros2
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
cd ../..
```

## 2. Start the robot or the simulator {#start}

**Simulator** — from `RBQ/`:

```bash
bash scripts/sim.bash
```

**Real robot** — put it in the [initial pose](/guides/common/initial-pose), power it on, and join its Wi-Fi
(`RBQ_xxxx`). Check that `ping 192.168.0.10` answers.

## 3. Set up DDS {#dds}

In every terminal you use for `ros2` commands:

```bash
source rbq_sdk/ros2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Simulator — loopback only
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'

# Real robot — your Wi-Fi interface (check with `ip link show`)
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="wlp4s0"/></Interfaces></General></Domain></CycloneDDS>'

ros2 topic list    # /rbq/... topics should appear
```

If no `/rbq/...` topics appear, see [Network & DDS](/software/sdk/ros/network).

## 4. Make it walk {#walk}

```bash
# Start the motors (Auto Start) — wait until /rbq/robot_status shows con_start: true
ros2 topic pub --once /rbq/cmd/auto_start std_msgs/msg/Bool "{data: true}"

# Turn on HighLevel command mode
ros2 topic pub --once /rbq/cmd/switch_control_mode std_msgs/msg/Bool "{data: true}"

# Stand up, then switch to walk
ros2 topic pub --once /rbq/cmd/switch_gait std_msgs/msg/Int8 "{data: 1}"
ros2 topic pub --once /rbq/cmd/switch_gait std_msgs/msg/Int8 "{data: 3}"

# Walk forward at 0.3 m/s — keep publishing, stop with Ctrl+C
ros2 topic pub -r 10 /rbq/cmd/high_level rbq_msgs/msg/HighLevelCommand \
'{vel_x: 0.3, vel_y: 0.0, omega_z: 0.0, gait_state: 3, gait_transition: false}'
```

::: tip Why keep publishing
As a safety measure, velocities are zeroed once the last command is older than 1 second. A command sent with
`--once` walks for about a second and stops.
:::

## Next {#next}

- [Command topics](/software/sdk/ros/topics/commands) — every command, with fields and ranges.
- [Status topics](/software/sdk/ros/topics/status) — robot state, IMU, joints, battery.
- [Service Reference](/software/sdk/ros/services) — read and change settings.
- [High Level Command example](/guides/sdk-ros/high-level) — drive with a joystick.
