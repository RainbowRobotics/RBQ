---
layout: doc
outline: deep
---

# Motion Services

Walking, payload and docking settings, robot information and trip counters, and motion actions such as emergency stop, auto start and gait switching. Request and response rules shared by every service are on [Service Reference](/software/sdk/ros/services#rules).

## Motion {#motion}

### `/rbq/motion/set_param`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` |
| Description | Set payload, walking, and docking parameters, and the [external CAN port](#external-can-port). All values here are numbers (integer or double); `ext_can.*` takes bools too. |

| Name | Unit | Description |
|:---|:---|:---|
| `payload.mass` | kg | Mass of the extra payload, used for CoM compensation |
| `payload.com_x` / `payload.com_y` / `payload.com_z` | m | Payload centre of mass, body frame |
| `dynamics.max_speed` | m/s | Upper limit of the walking speed |
| `dynamics.body_height` | m | Standing height offset relative to the default |
| `dynamics.body_tilt` | deg | Fixed body pitch while walking |
| `dock.offset_x` / `dock.offset_y` | m | Docking target offset |
| `dock.count_req` | — | Marker detection attempts before docking |
| `dock.count_try` | — | Docking failures allowed before giving up |

The `dynamics.*` ranges are those of the app's [Drive parameters](/manual/gui/motion-commands#drive-parameters).
A `payload.*` value outside the payload limits fails with `reason: validation_error`. The CoM limits are
|x| ≤ 0.5 m, |y| ≤ 0.3 m, |z| ≤ 0.4 m; the mass limit depends on the robot model.

::: warning Set `dynamics.max_speed` first
The robot applies the three `dynamics.*` values together. Until `dynamics.max_speed` has been set
once, `body_height` and `body_tilt` fail with `dynamics.max_speed not set yet - set it first`.
Send all three in one request to be safe. The stored values reset when the robot's software restarts.
:::

`payload.*` sets the first custom payload slot.

### `/rbq/motion/get_param`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/GetParameters` |
| Description | Read back the `set_param` names above, and read the robot information below. |

The `set_param` names come back as doubles (`type: 3`). `dynamics.max_speed` is unset until it has been set through `set_param`.

These names are read-only:

| Name | Value | Description |
|:---|:---|:---|
| `system.version` | string | Robot software version |
| `system.serial` | string | Serial number |
| `feature.arm` | string | Arm fitted: `rb1`, `rba1`, `lims_ex`, or `none` |
| `feature.wheel` · `feature.slam` · `feature.can_fd` · `feature.simulation` | bool | Wheels fitted · SLAM installed · CAN FD robot · running in the simulator |
| `feature.option` · `feature.option_version` | string | Installed option package and its version — empty when there is none |
| `trip.<counter>.distance_m` | double, m | Distance walked. `<counter>` is `total` (the robot's lifetime), `a` or `b` (cleared with `trip_reset`) |
| `trip.<counter>.time_s` | integer, s | Time the robot software has been running |
| `trip.<counter>.steps` | integer | Steps taken |

The trip counters are updated every 10 seconds.

### External CAN port {#external-can-port}

The `ext_can.*` names of `set_param` and `get_param` turn the [external CAN port](/software/sdk/ros/topics/can-port) on and off and set its mode — the same as `Settings` › `External CAN port` in the app. **CAN FD robots only.**

| Name | Type | Description |
|:---|:---|:---|
| `ext_can.enabled` | bool | `true` = open can2 to your device, `false` = back to the arm (1 Mbps / 4 Mbps CAN FD) |
| `ext_can.fd` | bool | CAN FD (`true`) or classic CAN (`false`) |
| `ext_can.bitrate` | integer, bps | `125000`, `250000`, `500000` or `1000000` |
| `ext_can.dbitrate` | integer, bps | CAN FD data rate: `1000000`, `2000000`, `4000000` or `5000000`, not below `bitrate` |
| `ext_can.restart_ms` | integer, ms | Rejoin the bus this long after a bus-off, `0` = never (at most `60000`) |

Read-only with `get_param`: `ext_can.active` (bool, frames flow), `ext_can.link_ok` (bool) and `ext_can.reject` (integer, result of the last change: `0` ok, `1` invalid value, `2` the arm is attached, `3` the link could not be brought up).

- Send every `ext_can.*` name you change **in one request**: the robot applies them together, once. The names you leave out keep their current value.
- The reply comes after the robot has applied the change (about a second; the port drops meanwhile). `reason` says why it failed — for example `the arm is attached on can2`.
- **Refused while a device holds control in the operator app** (`not owner`) — the robot cannot tell who sent a DDS request. Release control in the app first.
- The setting is saved on the robot and kept over a restart.

```bash
# Open the port as 500 kbps classic CAN
ros2 service call /rbq/motion/set_param rcl_interfaces/srv/SetParameters "{parameters: [
  {name: 'ext_can.enabled', value: {type: 1, bool_value: true}},
  {name: 'ext_can.fd', value: {type: 1, bool_value: false}},
  {name: 'ext_can.bitrate', value: {type: 2, integer_value: 500000}}]}"
# Give can2 back to the arm
ros2 service call /rbq/motion/set_param rcl_interfaces/srv/SetParameters "{parameters: [{name: 'ext_can.enabled', value: {type: 1, bool_value: false}}]}"
```

### Arm check at boot {#arm-boot-check}

`arm_boot_check` (bool) in `set_param` and `get_param` decides whether the robot looks for an arm at boot — the same as `Settings` › `Robot arm` in the app. On, the robot turns on the arm power at boot and waits up to 20 s for an arm to answer. The change applies from the next boot. **CAN FD robots only.**

```bash
ros2 service call /rbq/motion/set_param rcl_interfaces/srv/SetParameters "{parameters: [{name: 'arm_boot_check', value: {type: 1, bool_value: true}}]}"
```

### `/rbq/motion/set_service`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` |
| Description | Run motion actions and switch modes. |

| Name | Value | Description |
|:---|:---|:---|
| `estop` | bool, *true only* | Emergency stop — every joint goes to high damping. **The robot collapses.** Same as [`/rbq/cmd/emergency`](/software/sdk/ros/topics/commands#rbq-cmd-emergency) |
| `auto_start` | bool, *true only* | CAN check → Find Home → Control Start. Same as [`/rbq/cmd/auto_start`](/software/sdk/ros/topics/commands#rbq-cmd-auto-start) |
| `control_mode` | bool | `true` → HighLevel Command mode, `false` → joystick mode. Same as [`/rbq/cmd/switch_control_mode`](/software/sdk/ros/topics/commands#rbq-cmd-switch-control-mode) |
| `obstacle_avoid` | bool | Turn obstacle avoidance on or off — the same switch as **Obstacle Avoidance** in the app. Off after every software restart. Fails with `control not started` until control has started (`auto_start`) |
| `power_ch<N>` | bool | Turn PDU power port `N` on or off, for `N` from `0` to `31`. Port numbers are listed under [Power Control](/software/sdk/ros/topics/power-led#power-control) |
| `gait` | integer or string | Switch gait. Integer: a gait id from the [Gait State IDs](/software/sdk/ros/reference#gait-state-ids). String: one of the names below |
| `trip_reset` | string | Clear trip counter `a` or `b` (`0` and `1` are accepted too). The `total` counter cannot be cleared |
| `blackbox_save` | bool, *true only* | Save a black box record — the robot state and the cameras, from 30 s before the call to 30 s after it, the same as saving one from the app. The call returns at once; the record is finished when `complete` in its `meta.json` is `true`. Fails until the recorder has its first frames |

Gait names accepted by `gait` (case-insensitive):
`sitting`, `standing`, `aiming`, `trotting`, `trot_stairs`, `waving`, `trot_running`, `docking`, `rl_walk_vision`, `rl_walk`.
The names of the deprecated internal gaits (see [Gait State IDs](/software/sdk/ros/reference#gait-state-ids)) still
switch the gait but are not supported. Another id or name fails with `unknown gait id` / `unknown gait name`.
While the robot is not standing, a gait that raises it fails with `stand gate: …` when gear the robot does not know
keeps talking on the equipment bus and the payload weight is 0, or when an option program blocks standing.

::: danger
`estop` cuts joint torque at once and the robot falls. Sit the robot down first when testing.
:::

::: warning
While `obstacle_avoid` is on, the robot does not move if the obstacle avoidance program does not answer.
:::

**Examples:**

```bash
# Walking parameters — send all three together
ros2 service call /rbq/motion/set_param rcl_interfaces/srv/SetParameters \
  "{parameters: [
    {name: 'dynamics.max_speed',   value: {type: 3, double_value: 1.0}},
    {name: 'dynamics.body_height', value: {type: 3, double_value: 0.0}},
    {name: 'dynamics.body_tilt',   value: {type: 3, double_value: 0.0}}]}"

# Read the payload mass
ros2 service call /rbq/motion/get_param rcl_interfaces/srv/GetParameters "{names: ['payload.mass']}"

# Switch to standing by name
ros2 service call /rbq/motion/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'gait', value: {type: 4, string_value: 'standing'}}]}"

# Software version and distance walked
ros2 service call /rbq/motion/get_param rcl_interfaces/srv/GetParameters \
  "{names: ['system.version', 'trip.total.distance_m']}"
```
