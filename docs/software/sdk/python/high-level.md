---
layout: doc
outline: deep
---

# High Level Command — Python Example

**Source**: `rbq_sdk/python/example/sport/rbq_high_level.py`

Python port of [`rbq_high_level.cpp`](/software/sdk/cpp/high-level).  
Publishes `HighLevelCommand` at **50 Hz** over DDS, selects gaits from the terminal, and reads joystick velocity setpoints.

## Overview

Three concurrent actors:

| Actor | Rate | Role |
|-------|------|------|
| **Control loop thread** | 50 Hz | Publishes `HighLevelCommand` with current gait + velocity |
| **Joystick loop thread** | 100 Hz | Polls joystick and updates velocity setpoints |
| **Main thread** (terminal) | blocking | Reads gait names / IDs from stdin |

At startup the control loop publishes `switchControlMode = true` once (after 200 ms), enabling **EXT_JOY mode** on the robot stack. Without this, `HighLevelCommand` is ignored.

## Prerequisites

- `rbq_sdk_py` installed — see [Python SDK Overview](/software/sdk/python/overview).
- A Linux joystick device at `/dev/input/js*` (required to start).
- Robot stack running (simulation or hardware).

## Install & Run

```bash
cd RBQ/rbq_sdk/python
pip install -e .
```

```bash
cd RBQ/rbq_sdk/python/example/sport
python3 rbq_high_level.py [networkInterface] [joystickPath]

# Simulator / on-robot stack — interface defaults to lo
python3 rbq_high_level.py

# Real robot — pass the interface that reaches it
python3 rbq_high_level.py eth0
python3 rbq_high_level.py eth0 /dev/input/js1
```

Joystick auto-detection: prefers a device whose name contains "Logitech", "gamepad", "Xbox", or "wireless", then falls back to the first available `js*` node.  
Override via argument or `JOY=/dev/input/js1 python3 rbq_high_level.py eth0`.

## Terminal commands

```
list              # print the example's built-in list
standing          # switch to STANDING by name
3                 # switch to TROTTING by ID
waving            # switch to WAVING by name
```

## Supported gaits

| Name | ID | Description |
|------|----|-------------|
| `sitting` | 0 | Robot sits on the ground |
| `standing` | 1 | Neutral standing posture (default at startup) |
| `trotting` | 3 | MPC trot gait |
| `trot_stairs` | 4 | Stair-adaptive trot |
| `waving` | 5 | Slow walk gait |
| `rl_walk_vision` | 48 | RL walk that uses vision for the terrain |
| `rl_walk` | 49 | RL walk |

The robot does not start docking from `HighLevelCommand` — it ignores gait 10 there. Start docking on [`rt/rbq/cmd/dock`](/software/sdk/ros/topics/commands#rbq-cmd-dock) and
monitor it via the `docking_state` field of `RobotStatus` — it reports each stage and, on abort, the
failure reason. See the [docking-state table](/software/sdk/ros/topics/status#robot-status).

## Joystick velocity controls

| Axis | Maps to | Max value |
|------|---------|-----------|
| Left stick Y (forward) | `vel_x` | ±1.2 m/s |
| Left stick X (lateral) | `vel_y` | ±0.5 m/s |
| Right stick X (yaw) | `omega_z` | ±60 deg/s |

Deadzone of **0.12** applied before scaling.

> **`omega_z` units**: sent in **deg/s** — QuadWalk multiplies by D2R internally.

## DDS topics

| Direction | Topic | Message type |
|-----------|-------|--------------|
| Publish | `rt/rbq/cmd/high_level` | `HighLevelCommand_` |
| Publish | `rt/rbq/cmd/switch_control_mode` | `Bool_` |

## Key implementation notes

- **`gait_transition` flag**: A `threading.Lock`-protected `consume_gait_pending()` method ensures the flag is consumed exactly once per gait change — mirrors the C++ `std::atomic::exchange()` pattern.
- **`switchControlMode`**: Published once at startup after a 200 ms delay. If not published, the robot ignores `HighLevelCommand`.
- **Timing**: The control loop uses `time.monotonic()` and `time.sleep()` for 20 ms pacing. On slip, it resets `next_tick` to avoid clock drift.
- **No RT thread**: Unlike the C++ version, no real-time thread is used. `sudo` is not required.

## See also

- [High Level Command (C++)](/software/sdk/cpp/high-level)
- [Sport Client (Python)](/software/sdk/python/sport-client)
- [Low Level (RL Policy) (Python)](/software/sdk/python/low-level)
- [Python SDK Overview](/software/sdk/python/overview)
