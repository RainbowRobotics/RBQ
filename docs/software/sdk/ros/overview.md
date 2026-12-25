---
layout: doc
outline: deep
---

# RBQ SDK — ROS2 Overview

The **RBQ ROS2 SDK** (`rbq_sdk/ros2/`) lets ROS 2 Humble programs talk to the RBQ directly with standard
ROS 2 tools. There is **no driver node to run** — the robot's software speaks ROS 2-compatible DDS itself,
so `ros2 topic`, `ros2 service`, `rviz2` and `rqt` work as soon as your PC can reach the robot.

## What the ROS2 SDK provides

- **Robot control** — gait switching, posture and velocity commands, auto-docking, power ports, bottom LEDs.
- **Robot state** — robot status, IMU, joints, foot contact, odometry, battery, heartbeats.
- **Sensors** — depth, IR and RGB cameras, LiDAR, GPS.
- **Options** — RBA-1 arm and PTZ camera topics.
- **Services** — read and change motion, vision, camera and PTZ settings.
- **RViz2** — URDF robot model with a panel for live commands.

The full lists are in [Topic Reference](/software/sdk/ros/topics) and [Service Reference](/software/sdk/ros/services).

## System requirements

| Component | Requirement |
|-----------|-------------|
| OS | Ubuntu 22.04 |
| ROS 2 | Humble |
| RMW | `rmw_cyclonedds_cpp` |
| Python | 3.10 (Ubuntu 22.04 default) |

## Install

```bash
# 1. Get the SDK (once)
git clone https://github.com/RainbowRobotics/RBQ.git
cd RBQ

# 2. Install ROS 2 Humble and CycloneDDS (once) — see https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
sudo apt update && sudo apt install -y ros-humble-desktop \
    python3-colcon-common-extensions python3-rosdep \
    ros-humble-rmw-cyclonedds-cpp ros-humble-cyclonedds
sudo rosdep init && rosdep update
source /opt/ros/humble/setup.bash

# 3. Build the SDK workspace
cd rbq_sdk/ros2
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

Run `source rbq_sdk/ros2/install/setup.bash` in every new terminal, or add it to `~/.bashrc`.

## Connect to the robot {#real-robot}

1. Join the robot's Wi-Fi (or plug into its network) and check that `ping 192.168.0.10` answers.
2. Source the workspace and list the topics:

```bash
source rbq_sdk/ros2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 topic list
```

If no `/rbq/...` topics appear — common on a PC with both Wi-Fi and Ethernet — see
[Network & DDS](/software/sdk/ros/network).

## Try it in the simulator {#simulation}

Start the MuJoCo simulator, then list its topics from another terminal. The simulator uses only the PC's
own loopback interface `lo`, so point CycloneDDS at `lo`:

```bash
bash scripts/sim.bash

# in another terminal
source rbq_sdk/ros2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General><Discovery><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
ros2 topic list
```

## Run the examples

The `rbq_examples` package has four nodes:

```bash
source rbq_sdk/ros2/install/setup.bash
ros2 run rbq_examples rbq_high_level   # high-level velocity / posture commands
ros2 run rbq_examples rbq_target_go    # relative go-to-target navigation
ros2 run rbq_examples depth_to_pcl     # depth image → PointCloud2
ros2 run rbq_examples rbq_param motion get system.version   # any named setting or action (Services)
```

Walkthroughs: **[High-Level Control](/software/sdk/ros/high-level)** ·
**[Target-Go](/software/sdk/ros/target-go)** · **[Depth → PointCloud](/software/sdk/ros/depth-to-pcl)** ·
**[Services](/software/sdk/ros/services#by-category)** (`rbq_param <group> get|set|service …`).

## RViz2 visualization

See the robot model, its state and sensor data live, and send commands from the RViz2 panel.

```bash
# Simulator (default interface lo)
bash scripts/start_rviz.bash

# Real robot — give your PC's interface on the robot network (check with `ip link show`)
bash scripts/start_rviz.bash -i wlp4s0
```

<figure style="margin-top: 1rem; text-align: center;">
  <img src='/images/software/rviz.png' alt='RViz2 visualization' style="display: block; margin: 0 auto;" />
</figure>
