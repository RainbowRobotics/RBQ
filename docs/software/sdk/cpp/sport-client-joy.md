---
layout: doc
outline: deep
---

# Sport Client (Joystick) — C++ Example

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_sport_client_joy.cpp`

Drives the robot using a **gamepad / joystick** via the `SportClient` API.  
Analog sticks stream continuous `Move` velocity commands; buttons trigger discrete actions (Damp, StandUp/Down, gait switches).

## How it works

Two concurrent parts run together:

| Part | Rate | What it does |
|------|------|-------------|
| **Main thread** (joystick) | ~100 Hz | Reads joystick events, pushes discrete `SportCmd` entries onto a queue, updates atomic velocity setpoints |
| **Control loop thread** | 10 Hz | Drains the command queue first; if empty, calls `sport.Move(vx, vy, vyaw)` |

The control loop calls `sport.SetNoReply(true)` — commands are sent fire-and-forget without waiting for an RPC acknowledgement.

At start the control loop publishes `true` on `rt/rbq/cmd/switch_control_mode`: the robot acts on `Move` only in
HighLevel control mode, and answers `3205` (rejected) while it is off. Moving the robot's own gamepad stick turns the mode off again.

## Prerequisites

- RBQ SDK built and installed — see [C++ SDK Overview](/software/sdk/cpp/overview).
- A Linux joystick device (e.g. Logitech F710) available at `/dev/input/js*`.
- Robot stack running and reachable on the network interface you pass as `argv[1]`.

## Build

From `rbq_sdk/cpp/example/`:

```bash
bash scripts/setup.bash
bash scripts/build.bash
```

Binary: `bin-x86_64/rbq_sport_client_joy`

## Run

```bash
./bin-x86_64/rbq_sport_client_joy [networkInterface] [joystickPath]

# Simulator / on-robot stack — interface defaults to lo
./bin-x86_64/rbq_sport_client_joy

# Real robot — pass the interface that reaches it
# auto-detect joystick:
./bin-x86_64/rbq_sport_client_joy eth0
# explicit joystick device:
./bin-x86_64/rbq_sport_client_joy eth0 /dev/input/js1
```

If no joystick path is given, the binary auto-detects `js*` devices: it prefers a device whose name contains "Logitech", "gamepad", "Xbox", or "wireless", then falls back to the first available node, then `/dev/input/js0`.  
The `JOY` environment variable can also override the path.

## Gamepad bindings

The mapping follows the **Logitech F710 / Xbox layout** recognized by the Linux joystick driver.

### Button chords (checked first)

| Buttons pressed | Robot action |
|-----------------|-------------|
| **L2 + B** | `Damp` — high-damping emergency stop |
| **L2 + A** *(1st press)* | `StandUp` — stand up |
| **L2 + A** *(2nd press)* | `StandDown` — sit down |
| **START** | `DefaultMode` — walk gait (`49`) |
| **L2 + START** | `RunningMode` — the same walk gait (`49`); it speeds up on its own above 1.5 m/s |
| **L2 + X** | `RecoveryStand` — stand up |
| **R1 + X** | `Climb` — vision walk (`48`) |
| **BACK** | `StopMove` — stop in place |

### Analog stick velocity (continuous)

| Axis | Maps to | Max value |
|------|---------|-----------|
| Left stick Y (push forward) | `vel_x` (forward) | ±0.55 m/s |
| Left stick X (push left) | `vel_y` (lateral) | ±0.35 m/s |
| Right stick X | `vyaw` (yaw rate) | ±1.0 rad/s |

A deadzone of **0.12** is applied to all axes before scaling.

## Key implementation notes

- **`lock_toggle_to_prone`**: `L2+A` alternates between `StandUp` and `StandDown` on successive presses via a boolean toggle — matching the behavior of the A2 robot's built-in controller.
- **L2 as a button**: The LT trigger (`AXIS_LT`) counts as pressed when its axis value is above 0 — idle is −1, full press is +1.
- **Error streak logging**: Consecutive errors are counted; a message is printed every 50 failures to avoid log spam.

## See also

- [Sport Client (terminal)](/software/sdk/cpp/sport-client)
- [High Level Command](/software/sdk/cpp/high-level)
- [C++ SDK Overview](/software/sdk/cpp/overview)
