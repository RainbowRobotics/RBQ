---
layout: doc
outline: deep
---

# ParamClient API

`ParamClient` reads, sets and runs the robot's named settings and actions — robot information, trip counters, sound,
recording, obstacle avoidance, video and camera settings. The names are the same as the ROS 2
[services](/software/sdk/ros/services), so a name works the same from Python, C++ and ROS 2.

## Calls {#calls}

A `ParamClient` talks to one group of names: `motion`, `vision`, `camera`, `ptz` or `audio` — the
[service pages](/software/sdk/ros/services#by-category) list every name of each group. Every call blocks until the robot answers
(3 s by default).

```python
from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.param import ParamClient

ChannelFactoryInitialize(0, "eth0")

motion = ParamClient("motion")
motion.Init()                  # before the first call
info = motion.GetParam(["system.version", "trip.total.distance_m"])
print(info["system.version"], info["trip.total.distance_m"], "m")

audio = ParamClient("audio")
audio.Init()
audio.SetParam({"speaker_volume": 60, "output": "robot"})
r = audio.SetService({"play": "library/alarm.wav"})[0]
if not r.ok:
    print(r.reason)            # e.g. "not found"
```

| Method | Arguments | Does |
|--------|-----------|------|
| `ParamClient(group, timeout=3.0)` | `"motion"`, `"vision"`, `"camera"`, `"ptz"` or `"audio"` | Client for that group's names |
| `Init()` | — | Opens the services. Call it before the first call |
| `SetParam(params)` | `{name: value, …}` | Sets values. Returns one `ParamResult` per name, in order |
| `SetService(params)` | `{name: value, …}` | Runs actions and switches features. Returns one `ParamResult` per name |
| `GetParam(names)` | `[name, …]` | Reads values. Returns `{name: value}` |
| `SetTimeout(seconds)` | float | How long a call waits for the answer |

A value is a `bool`, `int`, `float` or `str`. `GetParam` gives `None` for a name the robot does not know or has no value for,
and when the robot did not answer.

`ParamResult` has `name`, `ok` and `reason`. One name failing does not stop the others in the same call — `reason` says why
(`unknown parameter`, `out of range (0..100)`, `true only`, …), and `no reply - is /rbq/<group> running on the robot?` when the
robot did not answer. A `dict` holds each name once — to send the same name twice, make two calls.

## SportClient or ParamClient {#which}

`SportClient` and `ArmClient` work the way Unitree's SDK does. `SportClient` even has its method names and numbers, so a program
written for it ports with few changes, but not unchanged: switch the namespace and the start line, and check the keys `GetState`
returns and the motions RBQ does not have (the flips). A program on Unitree's own Python SDK can instead run unchanged on
that SDK — see [SportClient API](/software/sdk/python/sport-client-api). `ParamClient` follows the ROS 2
services. They overlap — `SportClient.StandUp()` and `SetService({"gait": "standing"})` both stand the robot — and you can use
either. For anything `SportClient` does not have, use `ParamClient`.

## Examples {#examples}

The examples are in `rbq_sdk/python/example/param/`. Each takes the DDS interface first.

| Example | Does |
|---------|------|
| `rbq_param.py <iface> <group> get <name>…` / `set <name>=<value>…` / `service <name>=<value>…` | Any name, from the command line. A value is `true`/`false`, an integer, a number with a dot, or text |
| `rbq_robot_info.py <iface> [reset a\|b]` | Software version, serial number, fitted equipment and trip counters. `reset` clears trip `a` or `b` |
| `rbq_audio.py <iface> status` · `volume <0–100> [mic]` · `output <robot\|ptz>` · `play <path> [loop]` · `stop` · `record <seconds>` | Sound |
| `rbq_record.py <iface> snapshot` · `video <seconds> [front\|rear\|zoom\|thermal\|both] [folder]` · `blackbox` | Snapshot, black box, and video recording of the front, rear or PTZ camera — with a folder, also the download |
| `rbq_obstacle.py <iface> <margin> <range> <stop\|avoid> <mapping on\|off> [on\|off]` | Obstacle avoidance settings, and optionally avoidance itself |
| `rbq_can_port_config.py <iface> [off \| classic <bitrate> \| fd <bitrate> <data bitrate>]` (in `example/sport/`) | Show the external CAN port, turn it off, or open it as classic CAN or CAN FD — [External CAN port](/software/sdk/python/can-port#config) |

```bash
python3 rbq_param.py eth0 motion get system.version feature.arm trip.total.distance_m
python3 rbq_audio.py eth0 volume 60
python3 rbq_record.py eth0 video 10
```

To record the PTZ zoom camera for 30 seconds and download the file, give the camera, a folder and the robot's
[web account password and key](/software/media#record):

```bash
RBQ_PASS=<password> RBQ_PIN=sha256//<key> python3 rbq_record.py eth0 video 30 zoom ./clips
```
