---
layout: doc
outline: deep
---

# TF Topic {#tf-page}

The robot's pose on `/tf`. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

## TF {#tf}

### `/tf` {#tf-topic}

| Field | Value |
|:---|:---|
| Type | `tf2_msgs/TFMessage` |
| Direction | Pub |
| Hz | 50 |
| Description | Only `local_world → base_link` — the same pose as `/rbq/odometry`. There are no leg or sensor frames on `/tf`; each camera stream carries its pose on its own `…/tf` topic (see [Vision — Camera Sensors](/software/sdk/ros/topics/vision#vision-camera-sensors)). In the simulator, MuJoCo also broadcasts `base_link → <lidar>` at 2 Hz. |

> `/tf_static` (URDF fixed transforms) is published by the `rbq_description` `robot_state_publisher`, i.e.
> only when you run `ros2 launch rbq_description description.launch.py` — it is **not** emitted by the robot's core software.
