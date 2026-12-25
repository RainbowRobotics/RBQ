---
layout: doc
outline: deep
---

# Command Topics

Topics you publish to make the robot move, walk, dock or carry a payload. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

## Motion Commands {#motion-commands}

> **Stand gate** — While the robot is not standing, commands that would raise it — `switch_gait` (any gait but
> sitting), `dock`, `high_level` with `gait_transition: true`, `navigate_to` and `target_go` — are dropped without a
> reply when gear the robot does not know keeps talking on the equipment bus and the payload weight is 0, or when an
> option program blocks standing. The robot's system log records the refusal (`[StandGate] … refused`). Set the weight
> on [`/rbq/ref/payload_params`](#rbq-ref-payload-params) first.

### `/rbq/cmd/auto_start`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Bool` |
| Direction | Sub |
| Description | Full initialization sequence: CAN check → Find Home → Control Start. Robot must be in the correct [initial pose](/manual/operation/initial-pose). Monitor progress via `/rbq/robot_status` (`can_check`, `find_home`, `con_start` flags). Send `true`; `false` is ignored. |

### `/rbq/cmd/switch_gait`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Int8` |
| Direction | Sub |
| Description | Switch to the target gait by `gait_id`. See [Gait State Reference](/software/sdk/ros/reference#gait-state-ids) below. |

### `/rbq/cmd/switch_control_mode`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Bool` |
| Direction | Sub |
| Description | `true` → HighLevel Command mode (accepts `/rbq/cmd/high_level`). `false` → Joystick mode (default). While `false`, high-level commands are **ignored without any error**. |

### `/rbq/cmd/emergency`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Bool` |
| Direction | Sub |
| Description | Immediately set all joints to high-damping mode. **Robot collapses instantly.** Sit the robot down first if testing. Only `true` triggers it; `false` is ignored. |

### `/rbq/cmd/dock`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Int8MultiArray` |
| Direction | Sub |
| Description | Start the auto-docking sequence. `data[0]`: walk mode — `0` = wave (default), `1` = trot. `data[1]`: vision mode — `0` = blind (default), `1` = vision height feedback (trot only). Robot must be in Standing mode and the front or rear camera must see the ArUco marker (within 3 m recommended; the firmware aborts beyond 5 m). Monitor via `robot_status.docking_state`. |

### Gait IDs {#gait-ids}

`/rbq/cmd/switch_gait`, `HighLevelCommand.gait_state` and `robot_status.gait_id` share one gait ID list. See [Gait & Status Values](/software/sdk/ros/reference#gait-state-ids) for the IDs and the transition diagram.

## High-Level Control {#high-level-control}

### `/rbq/cmd/high_level`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/HighLevelCommand` |
| Direction | Sub |
| Description | Velocity and posture command. Behavior and valid ranges depend on the current gait. Requires HighLevel mode (`switch_control_mode: true`). If the last command is **older than 1 second, `vel_x` / `vel_y` / `omega_z` are treated as 0** (posture and height keep their last values). |

**Fields:**

| Field | Type | Unit | Description |
|:---|:---|:---|:---|
| `header` | `std_msgs/Header` | — | ROS header with timestamp |
| `identifier` | `string` | — | Optional label for logging/tracking |
| `roll` | `float32` | deg | Body roll. **Standing** `[-25, +25]` |
| `pitch` | `float32` | deg | Body pitch. **Standing** `[-20, +20]`, **Walk** (body tilt angle), **RL Walk** `[-25, +25]` |
| `yaw` | `float32` | deg | Body yaw twist. **Standing** `[-25, +25]` |
| `vel_x` | `float32` | m/s | Forward speed. **Walk** `[-1.0, +1.2]` / **RL Walk** `[-1.0, +2.5]` / **Stairs** `[-1.0, +1.0]` |
| `vel_y` | `float32` | m/s | Lateral speed. **Walk** `[-0.4, +0.4]` / **RL Walk** `[-0.7, +0.7]` / **Stairs** `[-0.4, +0.4]` |
| `omega_z` | `float32` | deg/s | Yaw rate. **Walk** `[-75, +75]` / **Stairs** `[-17, +17]` / **Wave** `[-20, +20]` / **RL Walk** `[-86, +86]` |
| `delta_body_h` | `float32` | m | Body height offset from default. **Standing/Walk** `[-0.15, +0.05]` / **RL Walk** `[-0.25, +0.10]` |
| `delta_foot_h` | `float32` | m | Swing foot lift offset. `[-0.06, +0.04]` |
| `gait_state` | `int8` | — | Target gait ID (see [Gait State Reference](/software/sdk/ros/reference#gait-state-ids)) |
| `gait_transition` | `bool` | — | `true` = transition to `gait_state` first, then apply command |

**Example commands:**

```bash
# 1. Turn on HighLevel command mode (once)
ros2 topic pub --once /rbq/cmd/switch_control_mode std_msgs/msg/Bool "{data: true}"

# 2. Switch to Walk (trot) — or send gait_transition: true once
ros2 topic pub --once /rbq/cmd/switch_gait std_msgs/msg/Int8 "{data: 3}"

# 3. Walk forward at 0.5 m/s — keep publishing (10 Hz), stop with Ctrl+C
ros2 topic pub -r 10 /rbq/cmd/high_level rbq_msgs/msg/HighLevelCommand \
'{identifier: "walk_fwd", vel_x: 0.5, vel_y: 0.0, omega_z: 0.0,
  gait_state: 3, gait_transition: false}'

# Rotate in place at 30°/s (Walk)
ros2 topic pub -r 10 /rbq/cmd/high_level rbq_msgs/msg/HighLevelCommand \
'{identifier: "turn", omega_z: 30.0, gait_state: 3, gait_transition: false}'

# Stop — zero velocity (or simply stop publishing; velocity drops to 0 after 1 s)
ros2 topic pub --once /rbq/cmd/high_level rbq_msgs/msg/HighLevelCommand \
'{identifier: "stop", gait_state: 3, gait_transition: false}'

# Standing posture (roll 15°, pitch 15°, yaw 20° — within the Standing ranges)
ros2 topic pub -r 10 /rbq/cmd/high_level rbq_msgs/msg/HighLevelCommand \
'{identifier: "standing_pose", roll: 15.0, pitch: 15.0, yaw: 20.0,
  gait_state: 1, gait_transition: true}'
```

::: tip Continuous walking needs periodic publishing
As a safety measure, velocities are zeroed once the last command is older than 1 second — so a
velocity command sent with `--once` stops the robot within a second. To keep it walking, publish
periodically, e.g. `ros2 topic pub -r 10 …` (stop with <kbd>Ctrl+C</kbd>). Also note that when
`gait_transition: true` and the current gait differs from `gait_state`, that message only performs
the gait transition and its velocities are ignored — switch the gait first, then stream velocities.
:::

### `/rbq/cmd/navigate_to`

| Field | Value |
|:---|:---|
| Type | `geometry_msgs/Pose2D` |
| Direction | Sub |
| Description | Move to a pose relative to the robot, measured from where it stands when the command arrives: `x` forward and `y` left in meters, `theta` the heading change in radians. Available in Standing and Wave modes. |

### `/rbq/cmd/target_go`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/TargetGo` |
| Direction | Sub |
| Description | Relative "go to target" navigation command (gait, mode, `x`/`y`/`theta`, offsets, and `slow`/`wide`/`vision` flags). See the [Target-Go example](/software/sdk/ros/target-go). |

## Payload & Option {#payload-option}

### `/rbq/ref/payload_params`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Float64MultiArray` |
| Direction | Sub |
| Description | Set external payload parameters for CoM compensation. `data: [mass_kg, com_x, com_y, com_z]` (meters). Used when carrying additional loads. This is a separate slot from the `payload.*` parameters of [`/rbq/motion/set_param`](/software/sdk/ros/services), so `get_param` does not read these values back. |

### `/rbq/ref/payload_slot`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Float64MultiArray` |
| Direction | Sub |
| Description | Set one payload slot. `data: [slot, mass_kg, com_x, com_y, com_z]` (meters). Same checks as `PUT /api/payload/parameters`; other slots are left as they are. |

### `/rbq/option/status`

| Field | Value |
|:---|:---|
| Type | `std_msgs/String` |
| Direction | Sub |
| Description | Status from the installed option's program, as JSON: `{"items":[{"key","label","value","unit","level"}]}` (`level` ok, warn or error; up to 64 items). The app reads it through `GET /api/option/status`. An `error` item received within 5 s lights the comm-lost lamp. |

### `/rbq/option/command`

| Field | Value |
|:---|:---|
| Type | `std_msgs/String` |
| Direction | Pub |
| Description | Commands to the installed option's program, as JSON `{"key","value"}`, sent by `POST /api/option/command`. |
