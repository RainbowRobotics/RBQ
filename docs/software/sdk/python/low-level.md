---
layout: doc
outline: deep
---

# Low Level (RL Policy) — Python Example

**Source**: `rbq_sdk/python/example/sport/rbq_low_level.py`

Python port of [`rbq_low_level.cpp`](/software/sdk/cpp/low-level).  
Subscribes to IMU, joystick, and leg-joint feedback topics, publishes joint position references, and runs a **learned walking policy (ONNX)** at 100 Hz.

## Behavior overview

A single **500 Hz control loop** (2 ms period) runs in a background thread. A keyboard-driven state machine controls which mode is active:

| State | Key | What the control loop does |
|-------|-----|---------------------------|
| **Idle** | — | Tracks `rt/rbq/ref/motion/_0` and republishes it as a pass-through |
| **Motion** | `x` / `z` | Cosine-interpolates joints to `ready` or `ground` postures |
| **Control** | `c` | Loads the ONNX policy, runs inference at **100 Hz** (every 5th tick), publishes `MotionRef_` |

## Prerequisites

- `rbq_sdk_py` installed — see [Python SDK Overview](/software/sdk/python/overview).
- **onnxruntime**: `pip install onnxruntime`
- A policy directory containing `info.json` and `policy.onnx`.
- Robot stack running (simulation or hardware).

## Install & Run

```bash
cd RBQ/rbq_sdk/python
pip install -e .
pip install onnxruntime
```

```bash
cd RBQ/rbq_sdk/python/example/sport
# networkInterface is optional — defaults to lo
python3 rbq_low_level.py -p <policyDir> [networkInterface]
# e.g.
python3 rbq_low_level.py -p ../../../../rbq_simulator/rbq_gym/policy/rbq10/
python3 rbq_low_level.py -p ../../../../rbq_simulator/rbq_gym/policy/rbq10/ eth0
```

> Unlike the C++ version, **`sudo` is not required** — Python does not use a real-time thread.

## Run with simulation

1. From `RBQ/`, start the simulator:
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
| `q` | Quit |
| `z` | Go to **ground** posture (folding → ground, ~4.8 s) |
| `x` | Go to **ready** posture (ground → folding → ready, ~2.8–5.6 s) |
| `c` | Start **Walk / Control** mode (loads policy from `-p`) |

Keyboard is read in non-canonical, no-echo mode — no Enter required.

## Policy directory

The `-p` directory must contain:

| File | Purpose |
|------|---------|
| `info.json` | Policy hyper-parameters (`run_name`, `policy_dt`, `action_scale`, stiffness/damping, obs/action sizes, normalization scales, default joint angles, command ranges) |
| `policy.onnx` | ONNX model exported from the training framework |

Supported policy names (from `info.json` `run_name`):

| Name | Observation vector | Notes |
|------|-------------------|-------|
| `rbq10` | gyro, proj_grav, command, dof_pos, dof_vel, action | Single-frame |
| `rbq10_trot` | gyro, proj_grav, command, 4×dof_pos history (0,2,4,6), 4×dof_vel history, action×2, added_mass | 7-frame history |
| `rbq10_trot_run` | Same as `rbq10_trot` | Faster run variant |

## DDS topics {#dds-topics}

| Direction | Topic | Type | Description |
|-----------|-------|------|-------------|
| Subscribe | `rt/rbq/joy` | `Joy_` | Joystick axes for velocity commands |
| Subscribe | `rt/rbq/imu` | `Imu_` | Angular velocity + orientation quaternion |
| Subscribe | `rt/rbq/leg_joint` | `LegJointInfo_` | Joint position and velocity (12 joints) |
| Subscribe | `rt/rbq/ref/motion/_0` | `MotionRef_` | Final blended reference (used in Idle) |
| Publish | `rt/rbq/ref/motion/_20` | `MotionRef_` | Joint position references with PD gains |
| Publish | `rt/rbq/cmd/motion/owner/_20` | `JointOwnershipCmd_` | Claim ownership of all 12 joints |

**`JointRef_` fields (each element of `leg_joint[12]` and `whl_joint[4]` in `MotionRef_`):**

| Field | Type | Unit | Description |
|:---|:---|:---|:---|
| `pos` | `float32` | rad | Position reference |
| `vel` | `float32` | rad/s | Velocity reference — **version 3 robots only**. A version 1 or 2 robot keeps it at `0` and logs once. This example leaves it `0`. |
| `torque` | `float32` | N·m | Feed-forward torque |
| `kp` | `float32` | Nm/rad | Position gain — a physical value on every robot version |
| `kd` | `float32` | Nm·s/rad | Damping gain |

The board applies `kp × (pos − position) + kd × (vel − velocity) + torque`.

## Joint ordering

Joints indexed 0–11:

`HR`: `HRR(0)`, `HRP(1)`, `HRK(2)` → `HL`: `HLR(3)`, `HLP(4)`, `HLK(5)` → `FR`: `FRR(6)`, `FRP(7)`, `FRK(8)` → `FL`: `FLR(9)`, `FLP(10)`, `FLK(11)`

## Key implementation notes

- **No RT thread**: Python's `time.sleep()` is used for 2 ms pacing. Timing jitter is higher than the C++ RT thread — acceptable for simulation and testing, but less suitable for highly dynamic real-robot use.
- **Observation pre-initialization**: `msg_imu`, `msg_leg`, and `msg_joy` are pre-initialized with zero defaults in `SharedState`. The policy runs immediately on launch even before the first DDS sample arrives; a throttled warning is printed if any subscriber is still cold.
- **Decimation**: Policy inference runs every 5th loop tick (100 Hz from the 500 Hz loop), matching `policy_dt` in `info.json`.
- **Ownership**: `JointOwnershipCmd_` is published once on entering Motion or Control state, claiming all 12 joints for owner slot `20`. There is no priority between owners — the last ownership command for a joint wins. When a joint changes owner, its `vel` starts at `0` until the new owner sends its own reference. An emergency stop takes every joint back to the robot and sets `vel` to `0`. Ownership requests that arrive while the stop runs (about 5 s) are ignored — send the request again after it.
- **Reference watch**: once a slot holds the legs, the robot expects a `MotionRef_` from it at least every **0.5 s**. If none comes — none after the ownership command, or none since the last one because the program stopped, crashed or lost the link — the robot does an emergency stop (the same damped sit as a fall) and writes the slot to the system log. Quitting the example (`q`) stops the references, so the robot sits 0.5 s later; a sit command clears the stop. Run low-level control on the robot PC or over a cable — a Wi-Fi gap longer than 0.5 s stops the robot too. A slot that holds only wheels gets them taken back instead (velocity and torque `0`).
- **Posture detection**: `go_to_motion_ready()` checks the four hip-pitch angles against 60° to determine if the robot is grounded, inserting a folding step if needed.

## Troubleshooting

| Problem | Likely cause |
|---------|-------------|
| No motion / topics silent | Stack not running or wrong network interface |
| `Policy, PolicyParams not loaded` | `-p` path wrong, or `info.json` / `policy.onnx` missing |
| `NaN or Inf in output data` | Policy received invalid observation; check IMU and joint topics |
| Timing warnings in log | System too loaded for 2 ms; close other processes |
| Robot sits down about 0.5 s after taking ownership; system log `sent no MotionRef since taking ownership` | References do not reach the robot — the `ref/motion` and `cmd/motion/owner` topics use different slot numbers, or the reference loop starts more than 0.5 s after the ownership command |

## See also

- [Low Level (RL Policy) (C++)](/software/sdk/cpp/low-level)
- [High Level Command (Python)](/software/sdk/python/high-level)
- [Python SDK Overview](/software/sdk/python/overview)
- [Isaac Gym](/software/simulator/rbq-gym)
- [Isaac Lab](/software/simulator/rbq-lab)
