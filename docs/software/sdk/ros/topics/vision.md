---
layout: doc
outline: deep
---

# Vision & GPS Topics

Camera, LiDAR and GPS topics. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

## Vision — Camera Sensors {#vision-camera-sensors}

All camera topics are published by the robot (**Pub**). Sensors are identified by **numeric id** —
`sensor_0`–`sensor_5` (the old name-based `sensor_bottom_N` / `sensor_front` / `sensor_rear` topics
are gone). Each stream has `/compressed`, `/camera_info`, and a per-stream `/tf` (`geometry_msgs/PoseStamped`).

| Sensor id | Location | Streams |
|:---:|:---|:---|
| `sensor_0`–`sensor_3` | Bottom/body depth sensors | `depth`, `ir` |
| `sensor_4` | **Front** RGB-D | `depth`, `rgb` |
| `sensor_5` | **Rear** RGB-D (also ArUco docking) | `depth`, `rgb` |

**Topic pattern:** `/rbq/vision/sensor_{N}/{stream}/{sub}`

| Topic | Type | Description |
|:---|:---|:---|
| `/rbq/vision/sensor_{N}/{stream}/compressed` | `sensor_msgs/CompressedImage` | Compressed frame (depth = PNG, ir/rgb = JPEG) |
| `/rbq/vision/sensor_{N}/{stream}/camera_info` | `sensor_msgs/CameraInfo` | Intrinsics + distortion |
| `/rbq/vision/sensor_{N}/{stream}/tf` | `geometry_msgs/PoseStamped` | Sensor pose relative to the body |
| `/rbq/vision/sensor_{4,5}/rgb/h264` | `sensor_msgs/CompressedImage` | The camera's own H.264 at 30 fps (`format` `h264`, one access unit per message, stamped at capture) — [Depth and color together](/software/sdk/video#depth) |

`{stream}` is `depth`/`ir` for `sensor_0`–`sensor_3`, and `depth`/`rgb` for `sensor_4`/`sensor_5`.

> Camera topics are sent **only while a subscriber is attached** — subscribe first, then read.

## Vision — LiDAR {#vision-lidar}

Robots with LiDAR (Livox) publish each unit's scan and its built-in IMU. `HAL` publishes them on the robot; the simulator publishes the same topics when started with `--payload livox`. Like the cameras, a topic is sent only while a subscriber is attached.

| Topic | Type | Description |
|:---|:---|:---|
| `/rbq/lidar/lidar_front` | `sensor_msgs/PointCloud2` | Front LiDAR scan |
| `/rbq/lidar/lidar_front/imu` | `sensor_msgs/Imu` | Front LiDAR's built-in IMU, at the sensor's own rate |
| `/rbq/lidar/lidar_rear` | `sensor_msgs/PointCloud2` | Rear LiDAR scan |
| `/rbq/lidar/lidar_rear/imu` | `sensor_msgs/Imu` | Rear LiDAR's built-in IMU, at the sensor's own rate |

- On the robot, each scan covers 0.1 s (about 10 Hz).
- Points and IMU are in the **raw sensor frame** (`frame_id` `lidar_front` or `lidar_rear`) — apply the sensor-to-body transform yourself. IMU acceleration is in m/s².
- Point fields (`point_step` 28): `x`, `y`, `z`, `intensity`, `time` (`float32`; `time` = seconds from `header.stamp`) and `timestamp` (`float64`, absolute seconds).

## GPS {#gps}

Available only when a GNSS receiver is installed and enabled in the robot's HAL settings (`[GPS] ENABLED=true`, receiver address in `[GPS] ADDR` and `PORT`). `HAL` forwards the receiver's sentences as they arrive, without parsing them.

| Topic | Type | Description |
|:---|:---|:---|
| `/rbq/gps/nmea` | `nmea_msgs/Sentence` | Raw NMEA `GGA`, `RMC` and `GST` sentences, `frame_id` `gps` |
| `/rbq/gps/ins` | `std_msgs/String` | Raw `DRPVAA` and `INSPVAXA` sentences from the receiver's INS |

> `nmea_msgs` is not part of a base ROS 2 install — install `ros-<distro>-nmea-msgs` to echo `/rbq/gps/nmea`.
