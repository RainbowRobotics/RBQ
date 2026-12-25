---
layout: doc
outline: deep
---

# Low Level (RL Policy) Python — Quick Start

**Source**: `rbq_sdk/python/example/sport/rbq_low_level.py`

Python port of the C++ `rbq_low_level` example. Loads an RL policy (`info.json` + `policy.onnx`) and drives leg joints via low-level joint control at 100 Hz.

## Install

```bash
cd RBQ/rbq_sdk/python
pip install -e .
pip install onnxruntime
```

## Run

```bash
cd RBQ/rbq_sdk/python/example/sport
python3 rbq_low_level.py -p <policyDir> [networkInterface]
```

```bash
# Simulator / on-robot stack — interface defaults to lo
python3 rbq_low_level.py -p ../../../../rbq_simulator/rbq_gym/policy/rbq10/

# Real robot
python3 rbq_low_level.py -p ../../../../rbq_simulator/rbq_gym/policy/rbq10/ eth0
```

`-p` is **required** — pass a directory containing `info.json` and `policy.onnx`.

> Unlike the C++ version, no `sudo` is needed (Python does not use a real-time thread).

## Run with simulation

1. From `RBQ/` root, start the simulator:
   ```bash
   bash scripts/sim.bash --no-gui
   ```
2. In the **RBQ** app on the same PC — started there, the desktop app finds this simulator on its own: **Control** → **Auto Start** → `STAND`. See [Control home](/manual/gui/control-home).
3. Run the example (interface defaults to `lo`):
   ```bash
   python3 rbq_low_level.py -p ../../../../rbq_simulator/rbq_gym/policy/rbq10/
   ```

## Keyboard controls

| Key | Action |
|-----|--------|
| `x` | Stand up (ready posture) |
| `z` | Sit down (ground posture) |
| `c` | Start walking (loads and runs policy) |
| `q` | Quit |

## Policy directory

Pre-trained policies are included in the repository:

```
rbq_simulator/rbq_gym/policy/rbq10/
├── info.json
└── policy.onnx
```

Supported policy names (from `info.json`): `rbq10`, `rbq10_trot`, `rbq10_trot_run`.

Trained your own policy with [Isaac Gym](/software/simulator/rbq-gym) or [Isaac Lab](/software/simulator/rbq-lab)?  
Point `-p` at the exported directory (`policy.onnx` + `info.json`).

## State machine

| State | How to enter | What happens |
|-------|-------------|-------------|
| Idle | (default) | Mirrors the stack's final joint reference |
| Motion | `x` or `z` | Cosine-interpolates to ready / ground posture |
| Control | `c` | Runs ONNX policy at 100 Hz, publishes joint references |

→ **C++ version**: [Low Level (C++)](/guides/sdk-cpp/low-level)
