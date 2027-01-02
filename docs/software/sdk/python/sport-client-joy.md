---
layout: doc
outline: deep
---

# Sport Client (Joystick) — Python Example

**Source**: `rbq_sdk/python/example/sport/rbq_sport_client_joy.py`

Python port of the C++ [`rbq_sport_client_joy`](/software/sdk/cpp/sport-client-joy).  
Drives the robot using a **gamepad / joystick** via the Python `SportClient` API.  
Analog sticks stream continuous `Move` velocity commands at **10 Hz**; buttons trigger discrete actions.

## How it works

Unlike the C++ version's two-thread design, the Python example uses a **single event loop** at 10 Hz:

1. Poll joystick events.
2. Check button chords → discrete action or analog-stick `Move`.
3. Call the matching `SportClient` method.
4. Sleep for the remainder of the 100 ms tick.

This is simpler and sufficient for the 10 Hz control rate that the SportClient high-level interface operates at.

Before the loop the example publishes `true` on `rt/rbq/cmd/switch_control_mode`: the robot acts on `Move` only in
HighLevel control mode, and answers `3205` (rejected) while it is off. Moving the robot's own gamepad stick turns the mode off again.

## Prerequisites

- `rbq_sdk_py` installed — see [Python SDK Overview](/software/sdk/python/overview).
- A Linux joystick device at `/dev/input/js*`.
- Robot stack running (simulation or hardware).

## Run

From `rbq_sdk/python/example/sport/`:

```bash
python3 rbq_sport_client_joy.py [networkInterface] [joystickPath]

# Simulator / on-robot stack — interface defaults to lo
python3 rbq_sport_client_joy.py

# Real robot — pass the interface that reaches it
# auto-detect joystick:
python3 rbq_sport_client_joy.py eth0
# explicit joystick:
python3 rbq_sport_client_joy.py eth0 /dev/input/js1
```

Joystick auto-detection order:
1. `argv[2]` if given and readable.
2. `$JOY` environment variable.
3. First `/dev/input/js*` device whose name matches `logitech`, `gamepad`, `x-box`, `xbox`, or `wireless`.
4. First available `/dev/input/js*` node.
5. `/dev/input/js0` as a last resort.

## Gamepad bindings

The mapping follows the **Logitech F710 / Xbox layout** on Linux.

### Button chords (checked first)

| Buttons pressed | Action |
|-----------------|--------|
| **L2 + B** | `Damp` — emergency stop |
| **L2 + A** *(1st press)* | `StandUp` — stand up |
| **L2 + A** *(2nd press)* | `StandDown` — sit down |
| **START** | `SwitchGait(ID_DEFAULT_MODE)` — walk gait (`49`) |
| **L2 + START** | `SwitchGait(ID_RUNNING_MODE)` — the same walk gait (`49`); it speeds up on its own above 1.5 m/s |
| **L2 + X** | `RecoveryStand` |
| **R1 + X** | `SwitchGait(ID_CLIMB_MODE)` — vision walk (`48`) |
| **BACK** | `StopMove` |

### Analog stick velocity (when no button is pressed)

| Axis constant | Physical | Maps to | Max |
|--------------|----------|---------|-----|
| `AXIS_LY` (1) | Left stick forward | `vel_x` | ±1.0 m/s |
| `AXIS_LX` (0) | Left stick left | `vel_y` | ±0.5 m/s |
| `AXIS_RX` (3) | Right stick left | `vyaw` | ±1.0 rad/s |

Deadzone: **0.12** on all axes.

## Axis and button index reference

```python
AXIS_LX, AXIS_LY, AXIS_RX = 0, 1, 3
AXIS_LT                    = 2      # L2 trigger; idle = -1, full press = +1
PAD_A, PAD_B, PAD_X, PAD_Y = 0, 1, 2, 3
PAD_LB, PAD_RB             = 4, 5   # L1, R1
PAD_BACK, PAD_START        = 6, 7
```

These match the standard **Xbox / Logitech F710** Linux `js*` mapping.  
If buttons or axes appear swapped on your controller, check with `jstest /dev/input/js0`.

## Key implementation notes

- **`edge` detection**: The `Joy` class stores `prev[]` and `edge[]` arrays. `edge[i]` is set to `True` only on a rising transition (button newly pressed, not held), and cleared by `end_frame()` at the end of each tick.
- **L2 as a button**: `L2 = joy.ax[AXIS_LT] > 0.0` — the trigger counts as pressed above 0.
- **`lock_toggle_to_prone`**: Alternates `StandUp` / `StandDown` on successive `L2+A` presses, matching the physical A2 controller behavior.
- **Error streak**: Consecutive non-zero return codes increment `err_streak`; a warning is printed every 50 failures.

## Differences from the C++ version

| Aspect | C++ | Python |
|--------|-----|--------|
| Thread model | 2 threads (joy + control) | Single loop at 10 Hz |
| Control rate | 10 Hz | 10 Hz |
| Joystick API | `Joystick` C++ class | Self-contained `Joy` Python class (raw `fcntl`/`struct`) |

## See also

- [Sport Client (Python)](/software/sdk/python/sport-client)
- [Sport Client Joystick (C++)](/software/sdk/cpp/sport-client-joy)
- [Python SDK Overview](/software/sdk/python/overview)
