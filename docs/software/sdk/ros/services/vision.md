---
layout: doc
outline: deep
---

# Vision Services

Video stream and obstacle avoidance settings, the live view, vision features, and recording. Request and response rules shared by every service are on [Service Reference](/software/sdk/ros/services#rules).

## Vision {#vision}

### `/rbq/vision/set_param` · `/rbq/vision/get_param`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` · `rcl_interfaces/srv/GetParameters` |
| Description | WebRTC video stream and obstacle avoidance settings. |

| Name | Value | Description |
|:---|:---|:---|
| `webrtc.width` / `webrtc.height` | integer, `16`–`7680` | Stream resolution in pixels. Setting one keeps the other |
| `webrtc.preset` | string | x264 encoder preset: `ultrafast`, `superfast`, `veryfast`, `faster`, `fast`, `medium`, `slow`, `slower`, `veryslow`, `placebo` |
| `obstacle.margin` | double, `0.2`–`0.5` m | Distance obstacle avoidance keeps from obstacles |
| `obstacle.range` | double, `0.5`–`1.0` m | How far to the side the avoidance path may go round an obstacle |

The `webrtc.*` values are kept across restarts. The `obstacle.*` values go back to their defaults when the vision
software restarts, and the robot does not report them: `get_param` returns them unset. Obstacle avoidance itself is
switched on with [`obstacle_avoid`](/software/sdk/ros/services/motion#motion).

`get_param` also reads the recording started with [`video_record`](#record):

| Name | Value | Description |
|:---|:---|:---|
| `recording` · `recording_seconds` | bool · integer | A recording is running, and for how long |
| `recording_path` | string | Its file, or the last one when nothing is running. Front and rear together give two, separated by a comma |
| `recording_error` | string | Why the robot stopped by itself: `robot storage is almost full`, `no video from the camera` (none in the first 15 seconds, or none for a minute later on, 30 minutes for the app's 3D view; with front and rear together, only when both are gone), `video writer ended unexpectedly`, `cannot start the video writer`. Empty otherwise |

### `/rbq/vision/set_service`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` |
| Description | Switch vision features and the live view. |

| Name | Value | Description |
|:---|:---|:---|
| `stream_live` | integer | Select the live view by id — `0` = none, `1` front, `2` rear, `3` left, `4` right, `11` stacked, `12` panorama, `13` stairs, `14` side by side, `15` dock; with the [PTZ camera payload](/manual/related-products/ptz-camera): `31` CCTV, `32` thermal, `33` CCTV and thermal stacked |
| `face_detect` | bool | Face detection (front and rear views). The controller app draws the boxes, so RTSP video and recordings do not have them |
| `point2go` | bool | Point-to-go overlay |
| `guide` | bool | Guide overlay |
| `day` | bool | `true` → day mode, `false` → night (IR) mode |
| `heightmap.stairs` | bool | Stairs detection in the height map |
| `heightmap.edge` | bool | Edge detection in the height map |
| `heightmap.align` | bool | Align the height map to the body yaw |
| `obstacle.mapping` | bool | Build the obstacle map. It is built anyway while obstacle avoidance is on |
| `obstacle.stop_mode` | bool | `true` → stop in front of an obstacle, `false` → walk round it |
| `video_record` | integer or bool | A view id (see `stream_live`) records that camera, for example `31` for the PTZ zoom camera. `true` records the front and rear cameras, `false` stops ([Recording](#record)) |
| `snapshot` | bool, *true only* | Save a snapshot of the cameras |

::: tip
`stream_live: 0` (no view) is accepted but ignored while other viewers are watching the stream.
:::

### Recording {#record}

```bash
# Record the PTZ zoom camera, look at the state, stop
ros2 service call /rbq/vision/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: video_record, value: {type: 2, integer_value: 31}}]}"
ros2 service call /rbq/vision/get_param rcl_interfaces/srv/GetParameters \
  "{names: [recording, recording_seconds, recording_path]}"
ros2 service call /rbq/vision/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: video_record, value: {type: 1, bool_value: false}}]}"
```

- The answer comes when the recording has actually started or stopped (a few seconds). A recording that cannot start fails
  with the reason, for example `PTZ camera is not connected` or `not enough robot storage`.
- What each view records, the limits, and how to list, download and delete the files are on
  [Record on the robot](/software/media#record). Snapshots also stay on the robot, and the app downloads them.
