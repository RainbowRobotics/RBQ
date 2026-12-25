---
layout: doc
outline: deep
---

# Service Reference — Request & Response Rules

Reference of the ROS 2 services the robot's onboard software exposes over CycloneDDS.

Like the [topics](/software/sdk/ros/topics), the services need no driver node. Each robot process
serves them directly over ROS 2-compatible DDS, so `ros2 service list` and `ros2 service call`
work as soon as the process is running. Use the same `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and
network interface as for the topics (see [Network & DDS](/software/sdk/ros/network)).

All services use the two standard `rcl_interfaces` types, so no extra workspace is needed:

| Type | Used by |
|:---|:---|
| `rcl_interfaces/srv/SetParameters` | `set_param` — set values; `set_service` — run actions and switch features |
| `rcl_interfaces/srv/GetParameters` | `get_param` — read values back |

## Request and response rules {#rules}

- **One result per parameter.** `SetParameters` returns one `results[i]` per `parameters[i]`, in the
  same order. A parameter fails on its own — the others in the same request still apply.
- **Failure reason.** A failed entry has `successful: false` and a short English `reason`
  (for example `unknown parameter`, `expects number`). A successful entry has an empty `reason`.
- **Up to 64 parameters per request.** A larger request is rejected as a whole: every `set_*` entry
  fails with `too many parameters (max 64)`, and every `get_param` value comes back unset.
- **Value type.** Set `value.type` explicitly (`1`=bool, `2`=integer, `3`=double, `4`=string).
  If you leave it at `0`, the robot uses the one value field you filled in. A zero value
  (`0`, `0.0`, empty string) cannot be detected that way, so always set the type when sending zero.
- **Unknown names in `get_param`** come back with `type: 0` (not set).
- **`set_service` takes bool values** unless the name says otherwise (`gait`, `trip_reset`, `stream_live`, `video_record`, `play`, `play_loop`).
  Entries marked *true only* fail with `true only` when sent `false`.
- **No password.** Any program on the robot's network can call these services — walk the robot, change
  obstacle avoidance, play a sound or record the robot's microphone. Keep the robot's network closed to
  devices you do not trust.

## Services by category {#by-category}

Each category has its own page.

| Category | Services | Process | Available when |
|:---|:---|:---|:---|
| [Motion](/software/sdk/ros/services/motion) | `/rbq/motion/*` — `set_param` · `get_param` · `set_service` | `Network` | Robot software is running |
| [Vision](/software/sdk/ros/services/vision) | `/rbq/vision/*` — `set_param` · `get_param` · `set_service` | `Streamer` | Vision software is running |
| [Camera](/software/sdk/ros/services/camera) | `/rbq/camera/*` — `set_param` · `get_param` · `set_service` | `HAL` | Vision software is running |
| [PTZ Camera](/software/sdk/ros/services/ptz) | `/rbq/ptz/*` — `set_param` · `get_param` · `set_service` | `Ptz` | The [PTZ camera payload](/manual/related-products/ptz-camera) is installed |
| [Audio](/software/sdk/ros/services/audio) | `/rbq/audio/*` — `set_param` · `get_param` · `set_service` | `Streamer` | Vision software is running |

The C++ and Python SDKs call the same services by the same names with `ParamClient`
([C++](/software/sdk/cpp/param-client) · [Python](/software/sdk/python/param-client)).
