---
layout: doc
outline: deep
---

# PTZ Camera Topics

Topics for the optional PTZ camera payload. Common notes (Pub/Sub, publish rate, Zenoh) are on [Topic Reference](/software/sdk/ros/topics).

## Vision — PTZ Camera {#vision-ptz-camera}

Available only when the optional [PTZ camera payload](/manual/related-products/ptz-camera) is
installed and the `Ptz` app is running. These topics publish at 20 Hz rather than the 500 Hz of the
motion state topics.

> Camera-direct control (SUNAPI · RTSP · ONVIF) — presets, focus, audio, and third-party VMS — is
> documented in [PTZ Camera API](/software/ptz-camera-api).

Both carry `std_msgs/Float64MultiArray` with the **same layout and units**, so a client reads back
what it sends.

| Index | Field | Unit | Range |
|:---:|:---|:---|:---|
| `data[0]` | pan | rad | `[-170°, +170°]` |
| `data[1]` | tilt | rad | `[-90°, +23°]` — **asymmetric**: `+` is down, only 23° |
| `data[2]` | zoom | × | `[1, 32]` |

### `/rbq/ptz`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Float64MultiArray` |
| Direction | Pub |
| Hz | 20 |
| Description | Measured pan/tilt angle and camera zoom. `data[2] == 0` means the payload has no CCTV camera configured, so there is no zoom to report. The zoom reading refreshes more slowly than pan/tilt and can lag it by a few hundred milliseconds. |

### `/rbq/cmd/ptz`

| Field | Value |
|:---|:---|
| Type | `std_msgs/Float64MultiArray` |
| Direction | Sub |
| Description | Absolute pan/tilt/zoom setpoint. Values outside the ranges above are clamped by the firmware. The message is ignored unless `data` holds exactly 3 finite values. A setpoint is latched — send once and the camera holds that pose. |

> **All three values are applied together.** Sending `[new_pan, 0, 0]` to change pan alone also
> drives tilt to 0 and resets zoom. Read `/rbq/ptz` first and echo back the fields you do not want
> to change.

While a [PTZ check](/manual/gui/maintenance#ptz-check) runs, `/rbq/cmd/ptz` is ignored, on DDS and on Zenoh
alike — the check has the PTZ to itself until it ends.

**Examples:**

```bash
# Read current state
ros2 topic echo --once /rbq/ptz

# Look 20° left, 10° down, 4x zoom  (0.349 rad, 0.175 rad)
ros2 topic pub --once /rbq/cmd/ptz std_msgs/msg/Float64MultiArray "{data: [0.349, 0.175, 4.0]}"

# Return to center at 1x
ros2 topic pub --once /rbq/cmd/ptz std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 1.0]}"
```

### `/rbq/ptz/events` {#rbq-ptz-events}

Sent once each time the PTZ zoom camera starts a detection. Detection is switched on with `detect_*` on [`/rbq/ptz/set_service`](/software/sdk/ros/services/ptz#ptz).

| Field | Value |
|:---|:---|
| Type | `std_msgs/String` |
| Direction | Pub |
| Hz | When a detection starts |
| Description | The names of the detections that just started, joined by commas: `motion`, `face`, `tamper`, `defocus` (for example `face` or `motion,face`). Nothing more is sent while a detection lasts. The camera always detects motion, a blocked camera and defocus while the head, zoom or robot moves, so those three are sent only after all three have been still for over 3 seconds; faces are always sent. The camera is polled every second, so a detection can arrive up to that late. |

```bash
ros2 topic echo /rbq/ptz/events
```

### `/rbq/ptz/thermal/temperature`

The temperature of every pixel seen by the PTZ payload's thermal camera. It follows the thermal
camera's frame rate, not the 20 Hz of the two topics above.

| Field | Value |
|:---|:---|
| Type | `sensor_msgs/Image` |
| Direction | Pub |
| Hz | Thermal camera frame rate |
| Description | One temperature frame. `encoding` is `32FC1`: each pixel is a `float32` in °C, row by row from the top-left pixel (`step` = `width` × 4). Values are the camera's readings as they are, below 0 °C included. `header.frame_id` is `thermal` and `header.stamp` is when the robot received the frame. |

> The robot sends this topic only while a subscriber is attached — subscribe first, then read.

```bash
# Time of the latest temperature frame
ros2 topic echo --once /rbq/ptz/thermal/temperature --field header
```

### `/rbq/ptz/thermal/roi` {#rbq-ptz-thermal-roi}

The temperature of each thermal region set with `thermal_roi` on [`/rbq/ptz/set_param`](/software/sdk/ros/services/ptz#ptz), measured by
the robot on every thermal frame.

| Field | Value |
|:---|:---|
| Type | `std_msgs/String` |
| Direction | Pub |
| Hz | Thermal camera frame rate, while at least one region is set |
| Description | JSON: `stamp` (`sec`, `nanosec` — the same time as that frame on `/rbq/ptz/thermal/temperature`), `width` and `height` of the thermal picture in pixels, `unit` (`celsius`) and `rois`, one per region in the order set: `id`, `type`, `pixels` (how many pixels were measured), `min` / `avg` / `max` in °C and `min_point` / `max_point` (`x`, `y` in pixels). A region with no pixel inside the picture has `pixels` 0 and `null` temperatures. |

```json
{"stamp": {"sec": 1796964391, "nanosec": 123000000}, "width": 384, "height": 288, "unit": "celsius",
 "rois": [{"id": 1, "type": "rect", "pixels": 4466, "min": 17.2, "avg": 20.09, "max": 28.0,
           "min_point": {"x": 191, "y": 120}, "max_point": {"x": 158, "y": 91}}]}
```

```bash
ros2 topic echo --once /rbq/ptz/thermal/roi
```
