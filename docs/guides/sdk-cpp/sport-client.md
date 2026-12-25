---
layout: doc
outline: deep
---

# Sport Client — Quick Start

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_sport_client.cpp`

Interactive terminal CLI that sends any SportClient command to the robot.

## Build

```bash
cd RBQ/rbq_sdk/cpp/example
bash scripts/setup.bash
bash scripts/build.bash
```

## Run

```bash
./bin-x86_64/rbq_sport_client [networkInterface]

# Simulator / on-robot stack — interface defaults to lo
./bin-x86_64/rbq_sport_client

# Real robot — pass the interface that reaches it
./bin-x86_64/rbq_sport_client eth0
```

## Usage

```
Input "list " to list all test option ...
list              ← print all commands
balance_stand     ← execute by name
1                 ← execute by ID
```

## Commands

| ID | Name | What it does |
|----|------|-------------|
| 0 | `damp` | Emergency stop — the robot collapses |
| 1 | `balance_stand` | Stand up |
| 2 | `stop_move` | Stop in place |
| 3 | `stand_down` | Sit down |
| 4 | `recovery_stand` | Stand up (same as `balance_stand`) |
| 5 | `move` | Rotate in place (`Move(0, 0, 0.5)`) |
| 6 | `switch_gait` | Switch to the walk gait (`49`) |
| 7 | `speed_level` | Fast: `move` speeds × 1.5 |
| 8 | `get_state` | Print the robot state |
| 9 | `body_height` | Body 10 cm lower |
| 10 | `stand_up` | Stand up (same as `balance_stand`) |
| 15 | `pose` | Body 10 cm lower, turned 0.2 rad |
| 16 | `euler` | Tilt the body |

> Body pose, speed level and the state keys are explained in the [SportClient API](/software/sdk/cpp/sport-client-api).

> `move` turns the robot only when control mode is HighLevel and a walking gait is active. The example turns
> control mode on at start (it publishes `true` on `rt/rbq/cmd/switch_control_mode` — ROS
> [`/rbq/cmd/switch_control_mode`](/software/sdk/ros/topics/commands#rbq-cmd-switch-control-mode)); moving the gamepad stick
> turns it off again, and then the robot answers `3205` (rejected). Run `switch_gait` (6) before `move`.

> Full list: type `list` at the prompt. An unknown command sends nothing.

## Notes

- The client uses `SetNoReply(true)` — fire-and-forget, no RPC wait.
- One request per line: the selected command is sent once each time you press Enter.

→ **Full reference**: [Sport Client (Software)](/software/sdk/cpp/sport-client)
