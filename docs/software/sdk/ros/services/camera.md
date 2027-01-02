---
layout: doc
outline: deep
---

# Camera Services

Camera configuration and camera actions. Request and response rules shared by every service are on [Service Reference](/software/sdk/ros/services#rules).

## Camera {#camera}

### `/rbq/camera/set_param` · `/rbq/camera/get_param`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` · `rcl_interfaces/srv/GetParameters` |
| Description | Read and write the camera configuration as `<SECTION>.<key>` — for example `MAIN.RS_PRESET_HIGH_DENSITY`. |

- `set_param` changes only keys that already exist; a typo fails with `unknown section` or `unknown key`.
  Any scalar value is accepted and stored as text. The change is saved and stays after a reboot.
- `get_param` returns the stored text (`type: 4`), or unset if the key does not exist.
- Each camera has its own section, `SENSOR_<N>`, with the same `N` as its sensor id
  ([Vision — Camera Sensors](/software/sdk/ros/topics/vision#vision-camera-sensors)). The stream keys:

| Key | Value | Description |
|:---|:---|:---|
| `ColorEnabled` | `true` / `false` | Color stream on or off |
| `DepthEnabled` | `true` / `false` | Depth stream on or off |
| `IrEnabled` | `true` / `false` | IR stream on or off |
| `FPS` | integer | Frame rate of the camera's streams |
| `ColorFPS` | integer | Color rate apart from `FPS` (front/rear OAK). Not in the file until you set it |
| `DepthSize` | `<width>x<height>` / `default` | Depth and IR size of the front/rear OAK. At most 1280×800, width a multiple of 16. `default` = 1280×720. Not in the file until you set it |
| `ColorSize` | `<width>x<height>` / `default` | Color size of the front/rear OAK. At most 1920×1080, even numbers. `default` = 1920×1080. Not in the file until you set it |
| `DepthMode` | `standard` (default) / `high_rate` | Depth mode of the front/rear OAK. `high_rate` = depth and IR at 640×400 and 30 fps, color at 15 fps (`FPS`, `ColorFPS` and `DepthSize` are ignored). Any other value, and `high_rate` on a slot that is not an OAK (the bottom RealSense cameras), is refused. Not in the file until you set it |
| `DepthWidth` · `DepthHeight` | integer | Depth size of the bottom RealSense cameras (`sensor_0` to `sensor_3`). Combinations checked with `FPS`: 640×360 at 15, 30, 60 and 90; 848×480 at 30 and 60; 1280×720 at 30. The front and rear OAK ignore these keys — use `DepthSize` |

- **A camera reads these keys only when it opens.**
  - The front and rear OAK reopen by themselves when one of these keys changes value (about 2 s). The keys in the same call take effect together.
  - For a bottom RealSense, close and reopen that camera with [`sensor_<N>.enabled`](#rbq-camera-set-service) (`false`, then `true`) after changing them.
  - Only that camera stops for a few seconds; the others keep streaming.
- `DepthSize` and `ColorSize` on a RealSense slot are refused.
- The change stays after a reboot. When you are done testing, run "back to the defaults" below.

::: warning
The front and rear cameras (`sensor_4`, `sensor_5`) stream depth at 15 fps (`FPS` = `15`) with 1280×720 frames by default.
The depth rate is set by the depth computation inside the camera, and it drops the larger and faster the color runs.
Measured (front and rear alike, depth frames the camera delivered):

| Depth | Color | Depth fps |
|:---|:---|:---|
| 1280×720, `FPS` = `30` | off · 640×360 · 1920×1080 | 30 fps at 1280×720 is not supported |
| 1280×800, `FPS` = `15` | 1920×1080 at 15 | 15 |
| 640×400 · 640×360, `FPS` = `30` | 1280×720 at 30, or 1920×1080 at 15 (`ColorFPS` = `15`) | 30 |
| 640×400, `FPS` = `30` | 1920×1080 at 30 | 10 |
| 640×400, `FPS` = `60` | off | 40 |
| 480×300, `FPS` = `60` | off | 55 |
| 320×200, `FPS` = `60` | off | 60 |
| 320×200, `FPS` = `60` | 1280×720 at 15 | 39 |

`/compressed` depth and color received over ROS 2 arrive at the same rate (measured: 1280×720 at 15, 640×400 at 30, 320×200 at 60 fps,
on a PC over Wi-Fi).
That changes the depth the robot itself uses for obstacle avoidance, stairs and docking on that camera, and far-range accuracy has
not been measured at sizes other than 1280×720 — test it on your site first.
For color at 30 fps, read [`rgb/h264`](/software/sdk/video#depth). With `ColorEnabled` = `false` on the front camera, the front video, docking-marker
detection with the front camera, `Point to Go` and the front black-box clip stop working.
:::

::: warning
A size and `FPS` combination a bottom camera does not support (for example 1280×720 at `60`) is accepted, but the camera sends no
frames and the robot power-cycles it to recover. Use the combinations in the table above.
:::

**Examples:** paste each block as is into a shell with ROS 2 sourced. Change `SENSOR_4` and `sensor_4` to `5` for the rear camera.

```bash
# Read the camera settings (front camera)
ros2 service call /rbq/camera/get_param rcl_interfaces/srv/GetParameters \
  "{names: ['SENSOR_4.FPS', 'SENSOR_4.DepthSize', 'SENSOR_4.ColorSize', 'SENSOR_4.ColorEnabled']}"
```

```bash
# Front camera: depth 640×400 at 30 fps, color 1280×720 at 30 fps (the camera reopens by itself, about 2 s)
ros2 service call /rbq/camera/set_param rcl_interfaces/srv/SetParameters \
  "{parameters: [
    {name: 'SENSOR_4.DepthSize', value: {type: 4, string_value: '640x400'}},
    {name: 'SENSOR_4.ColorSize', value: {type: 4, string_value: '1280x720'}},
    {name: 'SENSOR_4.FPS',       value: {type: 2, integer_value: 30}},
    {name: 'SENSOR_4.ColorFPS',  value: {type: 2, integer_value: 30}}]}"
```

```bash
# Front camera: depth 320×200 at 60 fps, color off (the camera reopens by itself, about 2 s)
ros2 service call /rbq/camera/set_param rcl_interfaces/srv/SetParameters \
  "{parameters: [
    {name: 'SENSOR_4.DepthSize',    value: {type: 4, string_value: '320x200'}},
    {name: 'SENSOR_4.ColorEnabled', value: {type: 1, bool_value: false}},
    {name: 'SENSOR_4.FPS',          value: {type: 2, integer_value: 60}}]}"
```

```bash
# Front camera: back to the defaults — depth 1280×720 at 15 fps, color 1920×1080 on (the camera reopens by itself)
ros2 service call /rbq/camera/set_param rcl_interfaces/srv/SetParameters \
  "{parameters: [
    {name: 'SENSOR_4.DepthSize',    value: {type: 4, string_value: 'default'}},
    {name: 'SENSOR_4.ColorSize',    value: {type: 4, string_value: 'default'}},
    {name: 'SENSOR_4.DepthMode',    value: {type: 4, string_value: 'standard'}},
    {name: 'SENSOR_4.ColorEnabled', value: {type: 1, bool_value: true}},
    {name: 'SENSOR_4.FPS',          value: {type: 2, integer_value: 15}},
    {name: 'SENSOR_4.ColorFPS',     value: {type: 2, integer_value: 15}}]}"
```

```bash
# Bottom camera 0: depth 848×480 at 30 fps, then reopen the camera to apply it
ros2 service call /rbq/camera/set_param rcl_interfaces/srv/SetParameters \
  "{parameters: [
    {name: 'SENSOR_0.FPS',         value: {type: 2, integer_value: 30}},
    {name: 'SENSOR_0.DepthWidth',  value: {type: 2, integer_value: 848}},
    {name: 'SENSOR_0.DepthHeight', value: {type: 2, integer_value: 480}}]}"
ros2 service call /rbq/camera/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'sensor_0.enabled', value: {type: 1, bool_value: false}}]}"
ros2 service call /rbq/camera/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'sensor_0.enabled', value: {type: 1, bool_value: true}}]}"

# Bottom camera 0: back to the default 640×360 at 15 fps (reopen the same way)
ros2 service call /rbq/camera/set_param rcl_interfaces/srv/SetParameters \
  "{parameters: [
    {name: 'SENSOR_0.FPS',         value: {type: 2, integer_value: 15}},
    {name: 'SENSOR_0.DepthWidth',  value: {type: 2, integer_value: 640}},
    {name: 'SENSOR_0.DepthHeight', value: {type: 2, integer_value: 360}}]}"
ros2 service call /rbq/camera/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'sensor_0.enabled', value: {type: 1, bool_value: false}}]}"
ros2 service call /rbq/camera/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'sensor_0.enabled', value: {type: 1, bool_value: true}}]}"
```

```bash
# Check the rate that actually arrives: frame rate of the depth topic (the size is width and height in depth/camera_info)
ros2 topic hz /rbq/vision/sensor_4/depth/compressed
```

The robot answers a value it does not take with `successful: false` and a reason — for example `at most 1280x800`,
`width must be a multiple of 16`, `DepthSize is for OAK cameras only`, `expects standard or high_rate`, `unknown key`.

### `/rbq/camera/set_service`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` |
| Description | Camera actions. |

| Name | Value | Description |
|:---|:---|:---|
| `ir_projector` | bool | IR projector of every depth camera on or off |
| `reload_config` | bool, *true only* | Reload the camera configuration. Cameras already open keep their stream settings until they are reopened |
| `sensor_<N>.enabled` | bool | Open (`true`) or close (`false`) camera sensor `N`. Sensor ids are listed under [Vision — Camera Sensors](/software/sdk/ros/topics/vision#vision-camera-sensors) |
