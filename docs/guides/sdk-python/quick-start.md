---
layout: doc
outline: deep
---

# RBQ Python SDK — Quick Start

Run a Python SDK example in 3 steps.

## 1. Clone and install

```bash
git clone https://github.com/RainbowRobotics/RBQ.git
cd RBQ

# Install the Python SDK
cd rbq_sdk/python
pip install -e .
cd ../..
```

## 2. Start the simulator (skip for real hardware)

The simulator runs in Docker — Docker is the only thing to install, and the script offers to install it when it is missing. The first run takes a few minutes to build its image. See [MuJoCo](/software/simulator/mujoco).

```bash
bash scripts/sim.bash --no-gui
```

In the **RBQ** app on the same PC — started there, the desktop app finds this simulator on its own: **Control** → **Auto Start** → `STAND`. See [Control home](/manual/gui/control-home).

## 3. Run an example

```bash
cd rbq_sdk/python/example/sport

# Terminal CLI
python3 rbq_sport_client.py

# Joystick control
python3 rbq_sport_client_joy.py
```

Both examples default to the loopback interface (`lo`) — the same one the
simulator and the on-robot stack use — so no argument is needed while the whole
stack runs on this PC.

**On a real robot**, pass the interface that reaches it as the first argument:

```bash
python3 rbq_sport_client.py eth0
```

Check your interface name with `ip link`.

## Examples overview

| Example | What it does |
|---------|-------------|
| [Sport Client →](/guides/sdk-python/sport-client) | Terminal CLI — test any command |
| [Sport Client (Joy) →](/guides/sdk-python/sport-client-joy) | Gamepad — full button mapping |
| [High Level Cmd →](/guides/sdk-python/high-level) | 50 Hz gait + joystick velocity |
| [Low Level (Policy) →](/guides/sdk-python/low-level) | Joint control + ONNX RL policy |

## Next {#next}

- [DDS Basics](/software/sdk/python/dds) — initialize DDS, publish and subscribe in your own program.
- [SportClient API](/software/sdk/python/sport-client-api) · [ArmClient API](/software/sdk/python/arm-client) — the request/response clients.
- [Topics](/software/sdk/ros/topics) — every topic the robot offers (add the `rt/` prefix).
