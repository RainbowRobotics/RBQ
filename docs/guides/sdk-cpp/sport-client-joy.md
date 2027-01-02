---
layout: doc
outline: deep
---

# Sport Client (Joystick) — Quick Start

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_sport_client_joy.cpp`

Gamepad-driven robot control via SportClient. Analog sticks → velocity, buttons → discrete actions.

## Build

```bash
cd RBQ/rbq_sdk/cpp/example
bash scripts/setup.bash
bash scripts/build.bash
```

## Run

```bash
./bin-x86_64/rbq_sport_client_joy [networkInterface] [joystickPath]

# Simulator / on-robot stack — interface defaults to lo
./bin-x86_64/rbq_sport_client_joy

# Real robot — pass the interface that reaches it
./bin-x86_64/rbq_sport_client_joy eth0
./bin-x86_64/rbq_sport_client_joy eth0 /dev/input/js1
```

Joystick is auto-detected from `/dev/input/js*` (prefers Logitech/Xbox by name).  
Override with `JOY=/dev/input/js1 ./bin-x86_64/rbq_sport_client_joy eth0`.

## Gamepad layout (Logitech F710 / Xbox)

### Button chords

| Hold + Press | Action |
|-------------|--------|
| **L2 + B** | E-stop (Damp) |
| **L2 + A** × 1 | StandUp (stand up) |
| **L2 + A** × 2 | StandDown (sit down) |
| **START** | Walk gait (`49`) |
| **L2 + START** | Running mode — the same walk gait (`49`) |
| **L2 + X** | Recovery stand |
| **R1 + X** | Climb — vision walk (`48`) |
| **BACK** | Stop move |

### Analog sticks

| Axis | Maps to | Max |
|------|---------|-----|
| L stick forward/back | vel_x | ±0.55 m/s |
| L stick left/right | vel_y | ±0.35 m/s |
| R stick left/right | vyaw | ±1.0 rad/s |

Deadzone: 0.12 on all axes.

→ **Full reference**: [Sport Client (Joystick)](/software/sdk/cpp/sport-client-joy)
