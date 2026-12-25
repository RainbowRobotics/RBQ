---
layout: doc
outline: deep
---

# RBQ C++ SDK — Quick Start

Get the SDK built and your first example running in 5 steps.

## 1. Clone the repository

```bash
git clone https://github.com/RainbowRobotics/RBQ.git
cd RBQ
```

> All scripts, SDK source code, and examples are in the repository root. Run all commands from `RBQ/` unless stated otherwise.

## 2. Build the C++ SDK

```bash
cd rbq_sdk/cpp/rbq_sdk_cpp

# First time only — download, build and install CycloneDDS system-wide
sudo bash scripts/build_dds.bash

# Build and install the SDK
sudo bash scripts/build.bash

cd ../../..
```

## 3. Build the examples

```bash
cd rbq_sdk/cpp/example

# Install build dependencies (first time only)
bash scripts/setup.bash

# Build examples
bash scripts/build.bash

cd ../../..
```

Binaries are placed in `rbq_sdk/cpp/example/bin-<arch>/`, for example `bin-x86_64/`.

## 4. Start the simulator (skip for real hardware)

The simulator runs in Docker — Docker is the only thing to install, and the script offers to install it when it is missing. The first run takes a few minutes to build its image. See [MuJoCo](/software/simulator/mujoco).

From the `RBQ/` root:

```bash
bash scripts/sim.bash --no-gui
```

Start the **RBQ** app on the same PC — the desktop app finds this simulator on its own:
1. **Control** on the hub → the control home opens.
2. **Auto Start** → press **Auto Start** in the dialog and wait for **Done**, then **Close**.
3. `STAND` on the motion card → the robot stands up.

See [Control home](/manual/gui/control-home) for the full screen.

## 5. Run your first example

From `rbq_sdk/cpp/example/`:

```bash
# Terminal-based command test
./bin-x86_64/rbq_sport_client

# Joystick control
./bin-x86_64/rbq_sport_client_joy

# High-level gait + velocity (requires joystick)
./bin-x86_64/rbq_high_level

# Low-level RL policy
sudo ./bin-x86_64/rbq_low_level -p ../../../rbq_simulator/rbq_gym/policy/rbq10/
```

Every example above defaults to the loopback interface (`lo`) — the same one the
simulator and the on-robot stack use — so no argument is needed while the whole
stack runs on this PC.

**On a real robot**, pass the interface that reaches it as the first argument:

```bash
./bin-x86_64/rbq_sport_client eth0
```

Check your interface name with `ip link`.  
For robot Wi-Fi (`RBQ_xxxx`), use the Wi-Fi interface (e.g. `wlp4s0`).

## Examples overview

| Example | Binary | What it does |
|---------|--------|-------------|
| [Sport Client →](/guides/sdk-cpp/sport-client) | `rbq_sport_client` | Terminal CLI — test any SportClient command |
| [Sport Client (Joy) →](/guides/sdk-cpp/sport-client-joy) | `rbq_sport_client_joy` | Gamepad — full button mapping |
| [High Level Cmd →](/guides/sdk-cpp/high-level) | `rbq_high_level` | 50 Hz gait + joystick velocity |
| [Low Level (Policy) →](/guides/sdk-cpp/low-level) | `rbq_low_level` | Joint control + ONNX RL policy |

→ **Build issues?** See [SDK Build Issues](/manual/troubleshooting/sdk-build)

## Next {#next}

- [DDS Basics](/software/sdk/cpp/dds) — initialize DDS, publish and subscribe in your own program.
- [SportClient API](/software/sdk/cpp/sport-client-api) · [ArmClient API](/software/sdk/cpp/arm-client) — the request/response clients.
- [Topics](/software/sdk/ros/topics) — every topic the robot offers (add the `rt/` prefix).
