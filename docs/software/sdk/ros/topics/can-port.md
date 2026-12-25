---
layout: doc
outline: deep
---

# External CAN Port Topics

Topics for the external CAN port. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

The CAN port that comes out of the body, opened for your own CAN device. **CAN FD robots only.** The port
is turned on and its bitrate set in the operator app (`Settings` › `External CAN port`) or with the
[`ext_can.*` names of `/rbq/motion/set_param`](/software/sdk/ros/services/motion#external-can-port). These topics carry frames and the port state. While the port is on the arm cannot be used.
The simulator has no CAN device, so the port stays off there.

### `/rbq/can/tx`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/CanFrame` |
| Direction | Sub |
| Description | One frame to put on the bus. `flags`: bit 0 (`1`) = CAN FD frame, bit 1 (`2`) = bit-rate switch (FD only), bit 2 (`4`) = 29-bit id. `data`: 0–8 bytes for classic CAN; 0–8, 12, 16, 20, 24, 32, 48 or 64 bytes for CAN FD. `stamp_ns` is ignored. A frame is dropped without notice while the port is off, and when it does not fit the link: a CAN FD frame on a port set to classic CAN, more than 8 bytes in a classic frame, a length CAN FD does not have, or an id above `0x7FF` without the 29-bit flag. Frames come in bursts — publish with history depth 64. See the [External CAN port example](/software/sdk/cpp/can-port). |

**Example: classic frame, id `0x123`, four bytes**
```bash
ros2 topic pub --once /rbq/can/tx rbq_msgs/msg/CanFrame "{id: 291, flags: 0, data: [1, 2, 3, 4]}"
```

### `/rbq/can/rx`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/CanFrame` |
| Direction | Pub |
| Hz | one message per frame |
| Description | Every data frame received on the bus, as it is — the robot does not filter by id. Remote (RTR) frames and error frames are not delivered; errors show only as counters in `/rbq/can/state`. Subscribe with history depth 64: several frames can arrive at once. |

**Fields:**

| Field | Type | Description |
|:---|:---|:---|
| `stamp_ns` | `uint64` | Robot wall clock [ns] when the frame was read |
| `id` | `uint32` | CAN id, 11-bit or 29-bit |
| `flags` | `uint8` | bit 0 (`1`) = CAN FD frame, bit 1 (`2`) = bit-rate switch, bit 2 (`4`) = 29-bit id |
| `data` | `uint8[<=64]` | Payload |

### `/rbq/can/state`

| Field | Value |
|:---|:---|
| Type | `rbq_msgs/CanState` |
| Direction | Pub |
| Hz | 10 |
| Description | Whether the port is open, the setting it runs with, the bus state and the frame counters. |

**Fields:**

| Field | Type | Description |
|:---|:---|:---|
| `active` | `bool` | The port is open to you — frames on `/rbq/can/tx` are sent only while this is `true` |
| `link_ok` | `bool` | The link came up with the setting below |
| `reject` | `uint8` | Result of the last setting change in the app: `0`=ok `1`=invalid value `2`=the arm is attached `3`=the link could not be brought up |
| `bus_state` | `uint8` | `0`=active `1`=warning `2`=passive `3`=bus-off |
| `tec`, `rec` | `uint8` | Transmit / receive error counters of the CAN controller |
| `fd` | `bool` | The port is set to CAN FD |
| `bitrate` | `uint32` | Bitrate [bps] |
| `dbitrate` | `uint32` | CAN FD data bitrate [bps] |
| `restart_ms` | `uint32` | Time after a bus-off until the port rejoins the bus [ms], `0` = it does not rejoin |
| `rx`, `tx` | `uint32` | Frames received / sent |
| `err` | `uint32` | Error frames |
| `bus_off` | `uint32` | Bus-off count |
| `rx_dropped` | `uint32` | Received frames lost inside the robot because the queue was full |
| `tx_dropped` | `uint32` | Frames to send that were lost — the queue was full or the bus did not take them |
