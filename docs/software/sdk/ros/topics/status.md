---
layout: doc
outline: deep
---

# Status Topics

Topics the robot publishes about its state, health, pose and sensors. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

## Robot Status {#robot-status}

### `/rbq/robot_status`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/RobotStatus` |
| Direction | Pub |
| Hz | 500 |
| Description | Overall robot status flags, gait state, and docking progress. |

**Fields:**

| Field | Type | Description |
|:---|:---|:---|
| `header` | `std_msgs/Header` | ROS header |
| `con_start` | `bool` | Motor control enabled |
| `ready_pos` | `bool` | Robot is in ready position |
| `ground_pos` | `bool` | Robot is in ground/sitting position |
| `force_con` | `bool` | Force control mode active |
| `ext_joy` | `bool` | HighLevel command mode on — `true` after `/rbq/cmd/switch_control_mode` `true` |
| `is_standing` | `bool` | Robot is physically standing |
| `can_check` | `bool` | CAN communication verified |
| `find_home` | `bool` | Encoder homing complete |
| `gait_id` | `int8` | Current gait. See [Gait State Reference](/software/sdk/ros/reference#gait-state-ids). |
| `is_fall` | `bool` | Fall detected |
| `docking_state` | `int8` | Docking progress (see table below) |
| `imu_success` | `bool` | IMU connected and operational |

**Docking State Values:**

| Value | Constant | Description |
|:---:|:---|:---|
| `-5` | `DOCKING_ABORTED` | Cancelled by user or external command — aborted |
| `-4` | `DOCKING_MAX_FAIL_CNT_REACHED` | Max retry count (10×) reached — aborted |
| `-3` | `DOCKING_MARKER_POS_INVALID_TOO_FAR` | Marker > 5 m — aborted |
| `-2` | `DOCKING_MARKER_NOT_FOUND` | Marker not found — aborted |
| `-1` | `DOCKING_FAILED` | Docking failed — auto retry |
| `0` | `DOCKING_OPERATION_MODE` | Normal operation (not docking) |
| `1` | `DOCKING_APPROACH_OFFSET` | Stage 1: offset approach |
| `2` | `DOCKING_APPROACH` | Stage 2: direct approach |
| `3` | `DOCKING_APPROACH_WIDE` | Stage 3: wide-stance approach |
| `4` | `DOCKING_SIT_DOWN` | Sitting down to connect |
| `5` | `DOCKING_SUCCESS` | Docked — charger physically connected |
| `6` | `DOCKING_SUCCESS_CHARGING` | Docked and charging |
| `7` | `DOCKING_SUCCESS_NO_CHARGING` | Docked but not charging |

### `/rbq/system_log`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/SystemLog` |
| Direction | Pub |
| Hz | Up to 10 (only while there are log lines) |
| Description | Robot-side log stream. Fields: `header`, `string log_level`, `string log_msg`. |

### `/rbq/joy`

| Field | Value |
|:---|:---|
| Type | `sensor_msgs/Joy` |
| Direction | Pub |
| Description | The robot's current joystick input state (passthrough). Axes `[0–5]`: left-X, left-Y, right-X, right-Y, L2, R2. Buttons `[0–14]`. With the app's default button setting, L2 and R2 stay at 0 and only L1 and R1 come through, in slots `[8]` and `[10]`. Published when a frame arrives; when the joystick link drops (no frame for 0.5 s) one all-zero message follows, so the last value never stays. |

## Heartbeat {#heartbeat}

Once a second, three `diagnostic_msgs/DiagnosticArray` topics report whether each part of the robot is alive — for monitoring tools that do not need the 500 Hz state topics. Each one publishes only while a subscriber is attached. `level` is `0` OK, `1` WARN, `2` ERROR, and `values` holds string `key`/`value` pairs.

### `/rbq/motion/heartbeat`

| Field | Value |
|:---|:---|
| Type | `diagnostic_msgs/DiagnosticArray` |
| Direction | Pub |
| Hz | 1 |
| Description | Published by `Network`. One status, `motion`: `level` `1` and `message` `fall detected` while the robot is down, otherwise `0` and `ok`. `values` repeat flags of [`/rbq/robot_status`](#robot-status) as `0`/`1` strings: `gait`, `gait_name`, `control_mode` (= `ext_joy`), `con_start`, `ready_pos`, `is_standing`, `is_fall`, `can_check`, `find_home`, `imu_success`, `docking_state`. |

### `/rbq/vision/heartbeat`

| Field | Value |
|:---|:---|
| Type | `diagnostic_msgs/DiagnosticArray` |
| Direction | Pub |
| Hz | 1 |
| Description | Published by `Streamer`. One status, `vision.programs`, with one value per vision program — `handler`, `hal`, `streamer`, `handeye`, `heightmap`, `slamnav`, `cctv`, `ptz`, `thermal`, `human_following`, `obstacleavoid`, `face_detection` — each `running`, `idle` (process up, work thread not running) or `stopped`. `level` `2` and `message` `vision ipc unavailable` when the program table cannot be read. |

### `/rbq/sensor/heartbeat`

| Field | Value |
|:---|:---|
| Type | `diagnostic_msgs/DiagnosticArray` |
| Direction | Pub |
| Hz | 1 |
| Description | Published by `HAL`. One status per sensor slot that is enabled or running, named `sensor_{N}`. `level` `2` (`message` `failed`) when the sensor failed, `1` when it is enabled but not detected, otherwise `0`. |

**Values:**

| Key | Description |
|:---|:---|
| `name` | Sensor name |
| `type` | `usbcam`, `realsense`, `oak`, `lidar`, `lan` or `unknown` |
| `enabled`, `detected`, `run` | `1` or `0` |
| `fps_rgb`, `fps_ir`, `fps_depth` | Frame rate per stream (cameras only) |
| `day`, `projector_on` | `1` or `0` (cameras only) |
| `fps_pointcloud` | Point-cloud rate (`lidar` only) |

## State Estimation {#state-estimation}

### `/rbq/odometry`

| Field | Value |
|:---|:---|
| Type | `nav_msgs/Odometry` |
| Direction | Pub |
| Hz | 500 |
| Description | Body pose and velocity in the world frame. Origin resets at startup. Fused from IMU and leg odometry. |

### `/rbq/foot_states`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/FootStates` |
| Direction | Pub |
| Hz | 500 |
| Description | Foot positions, velocities, and contact states for all 4 legs relative to the body center frame. |

**Fields:**

| Field | Type | Description |
|:---|:---|:---|
| `header` | `std_msgs/Header` | ROS header |
| `foot_position_rt_body` | `geometry_msgs/Point[4]` | Foot position relative to body center. +X=forward, +Y=left, +Z=up |
| `foot_velocity_rt_body` | `geometry_msgs/Point[4]` | Foot velocity relative to body frame |
| `foot_contact_est` | `uint8[4]` | Contact state per foot: `0` = `CONTACT_LOST`, `1` = `CONTACT_MADE` |
| `foot_force_est` | `float32[4]` | Estimated contact force [N] |

**Leg order:** `[0]` = Rear-Right, `[1]` = Rear-Left, `[2]` = Front-Right, `[3]` = Front-Left — the same `HR`, `HL`, `FR`, `FL` order as the joints

## Sensor Feedback {#sensor-feedback}

### `/rbq/imu`

| Field | Value |
|:---|:---|
| Type | `sensor_msgs/Imu` |
| Direction | Pub |
| Hz | 500 |
| Description | Raw IMU data. Sensor offset from body center: `(0.00665, 0.0, -0.0404)` m. Frame: +X = forward, +Y = left, +Z = up. Angular velocity range ±2000 °/s, acceleration range ±16 g. |

### `/rbq/joint_states`

| Field | Value |
|:---|:---|
| Type | `sensor_msgs/JointState` |
| Direction | Pub |
| Hz | 500 |
| Description | Joint names and positions [rad] for all 12 leg joints in standard ROS format. On a wheeled robot the 4 wheels follow as `joint_HRW`, `joint_HLW`, `joint_FRW`, `joint_FLW` (16 entries), matching the wheel URDF, so `robot_state_publisher` turns the wheels too. `velocity` and `effort` are left empty — read them from `/rbq/leg_joint` and `/rbq/wheel_joint`. |

### `/rbq/leg_joint`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/LegJointInfo` |
| Direction | Pub |
| Hz | 500 |
| Description | Detailed per-joint status for all 12 leg joints. `LegJointInfo` wraps `JointInfo[12] joint` — one `JointInfo` per joint (there is **no** `JointStatus` message). |

**Joint order (conventional):** `[0]`HRR `[1]`HRP `[2]`HRK `[3]`HLR `[4]`HLP `[5]`HLK `[6]`FRR `[7]`FRP `[8]`FRK `[9]`FLR `[10]`FLP `[11]`FLK — but each `joint[i]` carries its own 3-letter `name`, which is the authoritative identifier.

**`JointInfo` fields (each element of `joint[12]`):**

| Field | Type | Unit | Description |
|:---|:---|:---|:---|
| `pos` | `float32` | rad | Measured position |
| `vel` | `float32` | rad/s | Angular velocity |
| `acc` | `float32` | rad/s² | Always `0` — not filled |
| `torque` | `float32` | N·m | Measured torque |
| `kp` | `float32` | Nm/rad | Position gain |
| `kd` | `float32` | Nm·s/rad | Damping gain |
| `owner` | `int8` | — | Process owning the joint (`0`–`40`) |
| `ref_ff_torque` | `float32` | N·m | Reference feed-forward torque |
| `ref_position` | `float32` | rad | Reference (target) position |
| `ref_vel` | `float32` | rad/s | Reference velocity — `0` on a version 1 or 2 robot (version 3 only) |
| `current` | `float32` | A | Motor current |
| `temperature_board` | `int8` | °C | Control board temperature |
| `temperature_coil` | `int8` | °C | Motor coil temperature |
| `name` | `string≤3` | — | 3-letter joint name, e.g. `"HRR"` |
| `status` | `string≤3` | — | 3-letter lifecycle: `NON`/`CON`/`HOM`/`RUN` |
| `error_msg` | `string≤3` | — | 3-letter error code, e.g. `"JAM"`, `"OK"` |

**Reference limits** (RBQ10) — when you command the joints at low level, each reference is clamped to these limits, not rejected:

| Reference | Roll / Pitch | Knee | Wheel |
|:---|:---|:---|:---|
| Torque | ±100 N·m | ±150 N·m (−70 N·m in the folding direction) | ±30 N·m |
| `ref_vel` | ±44 rad/s | ±33 rad/s | ±144 rad/s |
| `pos` | Physical joint limit, widened on each side by torque limit ÷ `kp` (no limit while `kp` is 0) | same | No limit |

A NaN or Inf in any field holds that joint: `pos`, `kp` and `kd` keep their previous values, `torque` and `ref_vel` become 0, and a warning is logged.

### `/rbq/wheel_joint`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/WhlJointInfo` |
| Direction | Pub |
| Hz | 500 |
| Description | Measured state of the four wheels of a wheel robot (RBQ-W). `WhlJointInfo` wraps `JointInfo[4] joint` with the same fields as [`/rbq/leg_joint`](#rbq-leg-joint): `pos` is the wheel angle [rad] and `vel` its speed [rad/s]. A robot without wheels does not publish it. |

**Wheel order:** `[0]`HRW `[1]`HLW `[2]`FRW `[3]`FLW — the same order as `whl_joint` in `MotionRef`. Each `joint[i].name` carries the 3-letter name.
