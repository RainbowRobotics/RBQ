---
layout: doc
outline: deep
---

# High Level Command (Python) — Quick Start

**Source**: `rbq_sdk/python/example/sport/rbq_high_level.py`

Python port of the C++ `rbq_high_level` example. Publishes `HighLevelCommand` at 50 Hz, selects gaits via terminal, and controls velocity with a joystick.

## Install

```bash
cd RBQ/rbq_sdk/python
pip install -e .
```

## Run

```bash
cd RBQ/rbq_sdk/python/example/sport
python3 rbq_high_level.py [networkInterface] [joystickPath]

# Simulator / on-robot stack — interface defaults to lo
python3 rbq_high_level.py

# Real robot — pass the interface that reaches it
python3 rbq_high_level.py eth0
```

A joystick is required. The program auto-detects `/dev/input/js*` (prefers Logitech/Xbox by name).  
Override via argument or `JOY=/dev/input/js1 python3 rbq_high_level.py eth0`.

## Terminal usage

```
list              ← print the example's built-in list
standing          ← switch by name
3                 ← switch by ID (trotting)
waving            ← switch to wave gait
```

## Supported gaits

| Name | ID | Notes |
|------|----|-------|
| `sitting` | 0 | Sit down |
| `standing` | 1 | Default at startup |
| `trotting` | 3 | MPC trot |
| `trot_stairs` | 4 | Stair-climbing trot |
| `waving` | 5 | Wave gait |
| `rl_walk_vision` | 48 | RL walk with vision |
| `rl_walk` | 49 | RL walk |

The robot does not start docking from `HighLevelCommand` — it ignores gait 10 there. Start docking on [`rt/rbq/cmd/dock`](/software/sdk/ros/topics/commands#rbq-cmd-dock) and
monitor it via the `docking_state` field of `RobotStatus` — it reports each stage and, on abort, the
failure reason. See the [docking-state table](/software/sdk/ros/topics/status#robot-status).

## Joystick velocity

| Axis | Command | Max |
|------|---------|-----|
| L stick forward/back | `vel_x` | ±1.2 m/s |
| L stick left/right | `vel_y` | ±0.5 m/s |
| R stick left/right | `omega_z` | ±60 deg/s |

> `omega_z` is in **deg/s** — QuadWalk converts to rad/s internally.

## Important

The program sends `switchControlMode = true` at startup.  
Without this, the robot ignores `HighLevelCommand` and stays in joystick mode.

→ **C++ version**: [High Level Command (C++)](/guides/sdk-cpp/high-level)
