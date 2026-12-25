---
layout: doc
outline: deep
---

# Power & LED Topics

Topics for power ports, the battery and the bottom LEDs. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

## Power Control {#power-control}

### `/rbq/cmd/switch_power`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Int8MultiArray` |
| Direction | Sub |
| Description | Toggle a PDU power port. `data: [port_id, state]` — `state`: `1`=ON, `0`=OFF. While a board firmware update is running, turning port `0` or `1` on is ignored. |

**Port ID Reference** (port names are those of a version 1 or 2 robot — on a version 3 robot the same IDs switch the matching ports, but `2` does nothing: the external 48 V port is switched with `1`):

| `port_id` | Port |
|:---:|:---|
| `0` (`0x00`) | 48 V — Leg actuators |
| `1` (`0x01`) | 48 V — Add-on device (top) |
| `2` (`0x02`) | 48 V — External port (top) |
| `17` (`0x11`) | 12 V — LAN comm port (top) |
| `18` (`0x12`) | 12 V — LiDAR port (top) |
| `19` (`0x13`) | 12 V — CCTV port (top) |
| `20` (`0x14`) | 12 V — Thermal cam port (top) |
| `21` (`0x15`) | 12 V — IR LED (front/rear panel) |
| `22` (`0x16`) | 12 V — Speaker amplifier |
| `32` (`0x20`) | 5 V — Camera USB hub |
| `33` (`0x21`) | 5 V — Audio / side-cam USB hub |

**Example: turn on the 12 V LiDAR port** (port `18`)
```bash
ros2 topic pub --once /rbq/cmd/switch_power std_msgs/msg/Int8MultiArray "{data: [18, 1]}"
```

### `/rbq/battery`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/BatteryState` |
| Direction | Pub |
| Hz | 500 |
| Description | Battery status for the **dual** battery pack. Every field is a 2-element array (`[0]` = pack 0, `[1]` = pack 1). On a version 1 or 2 robot the power board reports one reading for both packs, so `charge_percentage`, `current` and `voltage` carry the same value in `[0]` and `[1]`; a version 3 robot reports each pack separately. |

**Fields:**

| Field | Type | Description |
|:---|:---|:---|
| `header` | `std_msgs/Header` | ROS header |
| `identifier` | `uint32[2]` | Per-pack identifier |
| `status` | `uint8[2]` | Not per pack: `[0]` = manual charger, `[1]` = charging station — `2` (Charging) while that charger is connected, otherwise `3` (Discharging). `0` (Unknown) and `1` (Missing) are not sent |
| `charge_percentage` | `uint8[2]` | State of charge `[0, 100]` % |
| `temperature` | `int8[2]` | Pack temperature [°C] |
| `current` | `float32[2]` | Load current [A] |
| `voltage` | `float32[2]` | Pack voltage [V] |

## Bottom LED {#bottom-led}

The two status LEDs under the body, one on each side. **Version 3 robots only** — on other robots the
command is rejected and no state is published. The simulator counts as one: Motion stands in for the
IF board and MuJoCo shows the two LEDs under the body. The same setting is reachable over REST as
`GET` / `PUT /api/led/bottom`.

### `/rbq/cmd/led_bottom`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/LedBottom` |
| Direction | Sub |
| Description | Set one or both bottom LEDs. `side`: `1`=right `2`=left `3`=both (the other LED keeps its setting). `mode`: `0`=off `1`=on `2`=blink. `rgb`: `uint8[3]`. `on_ms` / `off_ms`: blink on / off time `10`–`2550` ms (10 ms steps). `count`: blink repeats, `0`=forever. Out-of-range values are rejected (logged by Network on the robot). See the [Bottom LED example](/software/sdk/cpp/led-bottom). |

**Example: both LEDs blinking red, 0.5 s on / 0.5 s off, forever**
```bash
ros2 topic pub --once /rbq/cmd/led_bottom rbq_msgs/msg/LedBottom "{side: 3, mode: 2, rgb: [255, 0, 0], on_ms: 500, off_ms: 500, count: 0}"
```

### `/rbq/led_bottom`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/LedBottomState` |
| Direction | Pub |
| Hz | 1 |
| Description | What the IF board last reported — the setting it holds, the output after the power limit, and its firmware version. |

**Fields:**

| Field | Type | Description |
|:---|:---|:---|
| `age_ms` | `int32` | ms since the last report, `-1` = none yet |
| `configured` | `bool` | `false` = the IF board rebooted and holds no setting (Motion resends the last one) |
| `if_fw` | `uint32` | IF firmware version (`yyyymmddnn`), `0` = unknown |
| `right`, `left` | `LedBottomSide` | per-LED state, below |

`rbq_msgs/LedBottomSide`:

| Field | Type | Description |
|:---|:---|:---|
| `mode` | `uint8` | `0`=off `1`=on `2`=blink |
| `rgb` | `uint8[3]` | set colour |
| `on_ms`, `off_ms` | `uint16` | blink times [ms], `0` unless blinking |
| `count` | `uint8` | blink repeats, `0`=forever, `0` unless blinking |
| `actual` | `uint8[3]` | last output after the power limit, `0` when off |
| `limited` | `bool` | the power limit reduced the output within the last second |
| `legacy` | `bool` | set through the old command — the setting shown is approximate |
| `lpf_w` | `float32` | filtered LED power [W] |
