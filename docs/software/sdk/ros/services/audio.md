---
layout: doc
outline: deep
---

# Audio Services

The robot's sound: volume, which speaker and microphone to use, playing a sound and recording the robot's microphone. The same as the app's [Audio](/manual/gui/audio) popover and [Media](/manual/gui/media) sounds. Request and response rules shared by every service are on [Service Reference](/software/sdk/ros/services#rules).

## Audio {#audio}

### `/rbq/audio/set_param` · `/rbq/audio/get_param`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` · `rcl_interfaces/srv/GetParameters` |
| Description | Volume and the devices sound uses. Changes are kept across restarts. |

| Name | Value | Description |
|:---|:---|:---|
| `speaker_volume` | integer, `0`–`100` % | Speaker volume |
| `mic_volume` | integer, `0`–`100` % | Microphone gain |
| `output` | string, `robot` or `ptz` | Speaker to use while a PTZ camera is attached ([Where the sound goes](/manual/gui/audio#output)) |
| `input` | string, `robot` or `ptz` | Microphone to use while a PTZ camera is attached |

`get_param` also reads these names:

| Name | Value | Description |
|:---|:---|:---|
| `speaker_present` · `mic_present` | bool | The robot has a speaker · a microphone |
| `playing` · `playing_path` | bool · string | A sound is playing, and which one |
| `recording` · `recording_path` | bool · string | The robot's microphone is recording, and to which file |

`output` and `input` read back the device you chose. Without a PTZ camera, sound uses the robot's own speaker and microphone whatever you chose.

### `/rbq/audio/set_service`

| Field | Value |
|:---|:---|
| Type | `rcl_interfaces/srv/SetParameters` |
| Description | Play a sound and record the robot's microphone. |

| Name | Value | Description |
|:---|:---|:---|
| `play` | string | Play the sound at this path once. An empty string stops playback |
| `play_loop` | string | Play the sound at this path on a loop until `play` with an empty string |
| `record` | bool | `true` starts recording the robot's microphone, `false` stops. Fails with `no microphone` when there is none |

::: warning
`record` needs no password: any program on the robot's network can start the microphone
([Request and response rules](/software/sdk/ros/services#rules)).
:::

A path is a sound file on the robot — a sound uploaded or recorded in the app — as the robot's sound list gives it
([Audio › Play a sound file](/software/audio#audio-play)). Another path fails with `not found`.

**Examples:**

```bash
# Volume 60 % on the robot speaker
ros2 service call /rbq/audio/set_param rcl_interfaces/srv/SetParameters \
  "{parameters: [
    {name: 'speaker_volume', value: {type: 2, integer_value: 60}},
    {name: 'output',         value: {type: 4, string_value: 'robot'}}]}"

# Is a sound playing?
ros2 service call /rbq/audio/get_param rcl_interfaces/srv/GetParameters "{names: ['playing', 'playing_path']}"

# Stop playback
ros2 service call /rbq/audio/set_service rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'play', value: {type: 4, string_value: ''}}]}"
```
