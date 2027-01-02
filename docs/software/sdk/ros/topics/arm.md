---
layout: doc
outline: deep
---

# Arm Topics

Topics for the RBA-1 arm. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

## Arm (RBA-1) {#arm}

Published and read only on a robot with the RBA-1 arm. The C++ and Python `ArmClient` use the same topics — see the [C++ arm SDK](/software/sdk/cpp/arm).

### `/rbq/arm_joint`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/ArmJointInfo` |
| Direction | Pub |
| Hz | 500 |
| Description | Per-joint status of the arm. `ArmJointInfo` wraps `JointInfo[8] joint`: `[0]`–`[5]` are J0–J5, `[6]` is the gripper, `[7]` is empty. The fields are those of [`/rbq/leg_joint`](/software/sdk/ros/topics/status#rbq-leg-joint); `kp` and `kd` are the gains applied on the joint boards, in Nm/rad and Nm·s/rad. |

### `/rbq/arm_ee`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/TaskInfo` |
| Direction | Pub |
| Hz | 500 |
| Description | End effector, from the measured joint angles. `pos` [m], `vel` [m/s] and `omega` [rad/s] are in the body frame; `rot` (row-major 3×3), `rpy` [rad] and `quat` (w, x, y, z) give its orientation in the body frame. `acc`, `force`, `jacobian`, `kp` and `kd` are not filled (`0`). |

### `/rbq/arm_gravity`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/ArmJointInfo` |
| Direction | Pub |
| Hz | 500 |
| Description | Gravity torque of J0–J5 in `joint[0..5].torque` [N·m], computed from the measured joint angles with the body level. Every other field is `0`. Add it to your torque reference in torque control, or the arm falls. |

### `/rbq/cmd/arm/switch_control_mode`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Bool` |
| Direction | Sub |
| Description | `true` → external control: the arm follows `/rbq/cmd/arm/high_level`. `false` → gamepad (default). Refused during an arm emergency stop, and an arm emergency stop turns it back to `false`. |

### `/rbq/cmd/arm/high_level`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/ArmHighLevelCommand` |
| Direction | Sub |
| Description | End-effector velocity and gripper. Read only while the arm is in task-space control (Control Start) and external control is on. `lin_vel` [m/s] x forward, y left, z up; `ang_vel` [rad/s] roll, pitch, yaw about the end effector; `gripper` `1` open, `-1` close, `0` stop. Send it continuously: a command older than 0.5 s counts as `0`. |
