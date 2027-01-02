---
layout: doc
outline: deep
---

# Topic Reference — Common Notes

Complete reference of the ROS 2 topics exposed by the robot's onboard software over CycloneDDS.

There is **no separate driver node to run**. The robot's core software speaks ROS 2-compatible DDS
directly, so `ros2 topic`, `rviz2` and `rqt` work with the robot without any bridge process.

- **Pub** — robot publishes, your node subscribes
- **Sub** — your node publishes, robot subscribes

Custom message types (`rbq_msgs/*`, `api/*`) require sourcing the built workspace:
```bash
source rbq_sdk/ros2/install/setup.bash
```

> Topics whose name contains a token starting with `_` (e.g. `/rbq/_sim`, `/rbq/_user_command`,
> `/rbq/ref/motion/_0`) are **hidden** — `ros2 topic list` shows them only with `--include-hidden-topics`.

> **Publish rate** — The robot sends a **Pub** topic only while at least one subscriber is attached. Most state topics go out at about 500 Hz; the exceptions are listed on each topic (heartbeats and `/rbq/led_bottom` 1 Hz, `/tf` 50 Hz, `/rbq/system_log` at most 10 Hz, `/rbq/joy` only when a joystick frame arrives, PTZ 20 Hz). The `Hz` on each topic is this publish rate (as `ros2 topic hz` measures it), not how often the sensor value itself changes.

> **Zenoh** — A subset of these topics also exists on Zenoh with the same names and messages, so ROS 2 nodes on `rmw_zenoh` see it too: `/rbq/odometry` (500 Hz), `/rbq/robot_status` and `/rbq/battery` (50 Hz), `/rbq/led_bottom` (1 Hz), and the commands `/rbq/cmd/high_level`, `/rbq/cmd/switch_gait`, `/rbq/cmd/switch_control_mode`, `/rbq/cmd/dock`, `/rbq/cmd/auto_start`, `/rbq/cmd/led_bottom`, `/rbq/cmd/arm/high_level`, `/rbq/cmd/arm/switch_control_mode` and `/rbq/cmd/ptz`, and the PTZ thermal frames `/rbq/ptz/thermal/temperature` and regions `/rbq/ptz/thermal/roi`. Everything else is DDS only.

## Robot versions {#robot-versions}

Version 1, 2 and 3 robots use the **same topics with the same messages** — a program written for one works on the others. A few topics behave differently on a version 3 robot:

| Topic | Version 1 · 2 | Version 3 |
|:---|:---|:---|
| [`/rbq/cmd/led_bottom`, `/rbq/led_bottom`](/software/sdk/ros/topics/power-led#bottom-led) | Not available — the command is rejected and no state is published | Available |
| Low-level velocity reference `vel` ([`ref_vel`](/software/sdk/ros/topics/status#rbq-leg-joint)) | Ignored, kept at `0` | Applied |
| [`/rbq/battery`](/software/sdk/ros/topics/power-led#rbq-battery) | One reading for both packs — `[0]` and `[1]` are the same | Each pack separately |
| [`/rbq/cmd/switch_power`](/software/sdk/ros/topics/power-led#rbq-cmd-switch-power) | Every port ID in the table | Port `2` does nothing — the external 48 V port is switched with `1` |

## Topics by category {#by-category}

Each category has its own page.

| Category | Topics |
|:---|:---|
| [Commands](/software/sdk/ros/topics/commands) | `/rbq/cmd/auto_start` · `/rbq/cmd/switch_gait` · `/rbq/cmd/switch_control_mode` · `/rbq/cmd/emergency` · `/rbq/cmd/dock` · `/rbq/cmd/high_level` · `/rbq/cmd/navigate_to` · `/rbq/cmd/target_go` · `/rbq/ref/payload_params` · `/rbq/ref/payload_slot` · `/rbq/option/status` · `/rbq/option/command` |
| [Status](/software/sdk/ros/topics/status) | `/rbq/robot_status` · `/rbq/system_log` · `/rbq/joy` · `/rbq/motion/heartbeat` · `/rbq/vision/heartbeat` · `/rbq/sensor/heartbeat` · `/rbq/odometry` · `/rbq/foot_states` · `/rbq/imu` · `/rbq/joint_states` · `/rbq/leg_joint` · `/rbq/wheel_joint` |
| [Arm](/software/sdk/ros/topics/arm) | `/rbq/arm_joint` · `/rbq/arm_ee` · `/rbq/arm_gravity` · `/rbq/cmd/arm/switch_control_mode` · `/rbq/cmd/arm/high_level` |
| [Power & LED](/software/sdk/ros/topics/power-led) | `/rbq/cmd/switch_power` · `/rbq/battery` · `/rbq/cmd/led_bottom` · `/rbq/led_bottom` |
| [External CAN port](/software/sdk/ros/topics/can-port) | `/rbq/can/tx` · `/rbq/can/rx` · `/rbq/can/state` |
| [Vision & GPS](/software/sdk/ros/topics/vision) | `/rbq/vision/sensor_{N}/…` · `/rbq/lidar/lidar_front` · `/rbq/lidar/lidar_rear` · `/rbq/gps/nmea` · `/rbq/gps/ins` |
| [PTZ Camera](/software/sdk/ros/topics/ptz) | `/rbq/ptz` · `/rbq/cmd/ptz` · `/rbq/ptz/events` · `/rbq/ptz/thermal/temperature` · `/rbq/ptz/thermal/roi` |
| [TF](/software/sdk/ros/topics/tf) | `/tf` |
