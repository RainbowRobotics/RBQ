---
layout: doc
outline: deep
---

# Sport Client (Python) — Quick Start

**Source**: `rbq_sdk/python/example/sport/rbq_sport_client.py`

Python terminal CLI for sending SportClient commands.

## Install

```bash
cd RBQ/rbq_sdk/python
pip install -e .
```

## Run

```bash
cd RBQ/rbq_sdk/python/example/sport
python3 rbq_sport_client.py [networkInterface]

# Simulator / on-robot stack — interface defaults to lo
python3 rbq_sport_client.py

# Real robot — pass the interface that reaches it
python3 rbq_sport_client.py eth0
```

## Usage

```
Input "list " to list all test option ...
list            ← print all commands
balance_stand   ← execute by name
1               ← execute by ID
```

## Key commands

| ID | Name | What it does |
|----|------|-------------|
| 0 | `damp` | E-stop |
| 1 | `balance_stand` | Standing |
| 2 | `stop_move` | Stop in place |
| 3 | `stand_down` | Sit down |
| 4 | `recovery_stand` | Stand up (same as `balance_stand`) |
| 5 | `move` | Rotate in place |
| 6 | `switch_gait` | Switch to the walk gait (`49`) |
| 7 | `speed_level` | Fast: `move` speeds × 1.5 |
| 8 | `get_state` | Print the robot state |
| 9 | `body_height` | Body 10 cm lower |
| 10 | `stand_up` | Lock standing joints |
| 15 | `pose` | Body 10 cm lower, turned 0.2 rad |
| 16 | `euler` | Tilt the body |

> Body pose, speed level and the state keys are explained in the [SportClient API](/software/sdk/python/sport-client-api).

> `move` returns `0` but turns the robot only when control mode is HighLevel and a walking gait is active:
> publish `true` on `rt/rbq/cmd/switch_control_mode` (ROS
> [`/rbq/cmd/switch_control_mode`](/software/sdk/ros/topics/commands#rbq-cmd-switch-control-mode)), then run
> `switch_gait` (6) before `move`.

→ **Full reference**: [Sport Client (Python)](/software/sdk/python/sport-client)
