---
layout: doc
outline: deep
---

# ParamClient API

`ParamClient` reads, sets and runs the robot's named settings and actions — robot information, trip counters, sound,
recording, obstacle avoidance, video and camera settings. The names are the same as the ROS 2
[services](/software/sdk/ros/services), so a name works the same from C++, Python and ROS 2.

## Calls {#calls}

A `ParamClient` talks to one group of names: `motion`, `vision`, `camera`, `ptz` or `audio` — the
[service pages](/software/sdk/ros/services#by-category) list every name of each group. Every call blocks until the robot answers
(3 s by default).

```cpp
#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>

rbq_sdk::ChannelFactory::Instance().Init(0, "eth0");

rbq_sdk::ParamClient motion("motion");
const auto info = motion.GetParam({"system.version", "trip.total.distance_m"});
std::cout << info[0].toString() << ", " << info[1].toDouble() << " m\n";

rbq_sdk::ParamClient audio("audio");
audio.SetParam({{"speaker_volume", 60}, {"output", "robot"}});
const auto r = audio.SetService("play", "library/alarm.wav");
if (!r.ok) std::cout << r.reason << "\n";               // e.g. "not found"
```

| Method | Arguments | Does |
|--------|-----------|------|
| `ParamClient(group)` | `"motion"`, `"vision"`, `"camera"`, `"ptz"` or `"audio"` | Client for that group's names |
| `SetParam(entries)` / `SetParam(name, value)` | `{ {name, value}, … }` | Sets values. Returns one `ParamResult` per name, in order |
| `SetService(entries)` / `SetService(name, value)` | `{ {name, value}, … }` | Runs actions and switches features. Returns one `ParamResult` per name |
| `GetParam(names)` | `{name, …}` | Reads values. Returns one `Param` per name, in order |
| `SetTimeout(ms)` | `std::chrono::milliseconds` | How long a call waits for the answer (default 3 s) |

A value (`rbq_sdk::Param`) is made from `bool`, an integer, `double` or a string as you write it — `60`, `0.3`, `true`,
`"robot"`. Read one back with `type()` (`Param::Bool`, `Integer`, `Double`, `String`, or `NotSet`) and `toBool()`,
`toInt()`, `toDouble()` or `toString()`. `isSet()` is `false` for a name the robot does not know or has no value for, and when
the robot did not answer.

`ParamResult` has `name`, `ok` and `reason`. One name failing does not stop the others in the same call — `reason` says why
(`unknown parameter`, `out of range (0..100)`, `true only`, …), and `no reply - is /rbq/<group> running on the robot?` when the
robot did not answer.

## SportClient or ParamClient {#which}

`SportClient` and `ArmClient` work the way Unitree's SDK does. `SportClient` even has its method names and numbers, so a program
written for it ports with few changes, but not unchanged: switch the namespace and the start line, and check the keys `GetState`
returns and the motions RBQ does not have (the flips). A program on Unitree's own Python SDK can instead run unchanged on
that SDK — see [SportClient API](/software/sdk/python/sport-client-api). `ParamClient` follows the ROS 2
services. They overlap — `SportClient::StandUp()` and `SetService("gait", "standing")` both stand the robot — and you can use
either. For anything `SportClient` does not have, use `ParamClient`.

## Examples {#examples}

The examples are in `rbq_sdk/cpp/example/src/rbq/` and build with the others (`bash scripts/build.bash` in `rbq_sdk/cpp/example/`).
Each takes the DDS interface first.

| Example | Does |
|---------|------|
| `rbq_param <iface> <group> get <name>…` / `set <name>=<value>…` / `service <name>=<value>…` | Any name, from the command line. A value is `true`/`false`, an integer, a number with a dot, or text |
| `rbq_robot_info <iface> [reset a\|b]` | Software version, serial number, fitted equipment and trip counters. `reset` clears trip `a` or `b` |
| `rbq_audio <iface> status` · `volume <0–100> [mic]` · `output <robot\|ptz>` · `play <path> [loop]` · `stop` · `record <seconds>` | Sound |
| `rbq_record <iface> snapshot` · `video <seconds> [front\|rear\|zoom\|thermal\|both] [folder]` · `blackbox` | Snapshot, black box, and video recording of the front, rear or PTZ camera — with a folder, also the download |
| `rbq_obstacle <iface> <margin> <range> <stop\|avoid> <mapping on\|off> [on\|off]` | Obstacle avoidance settings, and optionally avoidance itself |
| `rbq_can_port_config <iface> [off \| classic <bitrate> \| fd <bitrate> <data bitrate>]` | Show the external CAN port, turn it off, or open it as classic CAN or CAN FD — [External CAN port](/software/sdk/cpp/can-port#config) |

```bash
./bin-x86_64/rbq_param eth0 motion get system.version feature.arm trip.total.distance_m
./bin-x86_64/rbq_audio eth0 volume 60
./bin-x86_64/rbq_record eth0 video 10
```

To record the PTZ zoom camera for 30 seconds and download the file, give the camera, a folder and the robot's
[web account password and key](/software/media#record):

```bash
RBQ_PASS=<password> RBQ_PIN=sha256//<key> ./bin-x86_64/rbq_record eth0 video 30 zoom ./clips
```
