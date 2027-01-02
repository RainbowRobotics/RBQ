---
layout: doc
outline: deep
---

# Low Level (RL Policy) — Quick Start

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_low_level.cpp`

Runs a learned walking policy (ONNX) on the robot at 100 Hz via low-level joint control.

## Build

```bash
cd RBQ/rbq_sdk/cpp/example
bash scripts/setup.bash
bash scripts/build.bash
```

## Run

From `RBQ/rbq_sdk/cpp/example/`:

```bash
# Use sudo for real-time thread; without sudo = normal thread
sudo ./bin-x86_64/rbq_low_level -p <policyDir> [networkInterface]

# Simulator / on-robot stack — interface defaults to lo
sudo ./bin-x86_64/rbq_low_level -p ../../../rbq_simulator/rbq_gym/policy/rbq10/

# Real robot — pass the interface that reaches it
sudo ./bin-x86_64/rbq_low_level -p ../../../rbq_simulator/rbq_gym/policy/rbq10/ eth0
```

`-p` is **required** — pass a directory containing `info.json` and `policy.onnx`.  
`networkInterface` is optional and defaults to `lo`.

## Run with simulation

1. From `RBQ/` root, start the simulator:
   ```bash
   bash scripts/sim.bash --no-gui
   ```
2. In the **RBQ** app on the same PC — started there, the desktop app finds this simulator on its own: **Control** → **Auto Start** → `STAND`. See [Control home](/manual/gui/control-home).
3. Run the example:
   ```bash
   sudo ./bin-x86_64/rbq_low_level -p ../../../rbq_simulator/rbq_gym/policy/rbq10/
   ```

## Keyboard controls

| Key | Action |
|-----|--------|
| `x` | Stand up (ready posture) |
| `z` | Sit down (ground posture) |
| `c` | Start walking (loads policy) |
| `q` | Quit |

## Policy directory

Pre-trained policies are in the repository at:
```
rbq_simulator/rbq_gym/policy/rbq10/
├── info.json
└── policy.onnx
```

Trained your own policy with [Isaac Gym](/software/simulator/rbq-gym) or [Isaac Lab](/software/simulator/rbq-lab)?  
Point `-p` at the exported directory (`policy.onnx` + `info.json`).

## State machine

| State | How to enter | What happens |
|-------|-------------|-------------|
| Idle | (default) | Mirrors the stack's final reference |
| Motion | `x` or `z` | Interpolates to ready / ground posture |
| Control | `c` | Runs ONNX policy at 100 Hz, publishes joint references |

→ **Full reference**: [Low Level (RL Policy)](/software/sdk/cpp/low-level)
