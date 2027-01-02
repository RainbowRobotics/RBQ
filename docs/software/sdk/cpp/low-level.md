---
layout: doc
outline: deep
---

# Low Level (RL Policy) — C++ Example

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_low_level.cpp`

Low-level joint control example that subscribes to IMU, joystick, and leg-joint feedback topics, publishes joint position references and ownership commands, and optionally runs a **learned walking policy (ONNX)**.

## Behavior overview

The application has a single **500 Hz control loop** (2 ms period) and a keyboard-driven state machine with three states:

| State | Key | What the control loop does |
|-------|-----|---------------------------|
| **Idle** | — | Tracks the stack's final reference (`rt/rbq/ref/motion/_0`) and republishes it — acts as a transparent pass-through |
| **Motion** | `x` / `z` | Interpolates joints to `ready` or `ground` postures using `JointControl` cosine trajectories |
| **Control** | `c` | Loads the ONNX policy, runs inference at **100 Hz** (decimation 5 of the 2 ms loop), publishes `MotionRef` with policy gains |

## Prerequisites

- RBQ SDK built and installed — see [C++ SDK Overview](/software/sdk/cpp/overview).
- **onnxruntime** library — installed by `rbq_sdk/cpp/example/scripts/setup.bash`.
- A policy directory containing `info.json` and `policy.onnx`.
- Robot stack running (simulation or hardware).

## Build

From `rbq_sdk/cpp/example/`:

```bash
bash scripts/setup.bash
bash scripts/build.bash
```

Binary: `bin-x86_64/rbq_low_level`

## Run

From `rbq_sdk/cpp/example/`:

```bash
# Requires root for RT thread; use without sudo for a normal thread
sudo ./bin-x86_64/rbq_low_level -p <policyDir> [networkInterface]

# Simulator / on-robot stack — interface defaults to lo
sudo ./bin-x86_64/rbq_low_level -p ../../../rbq_simulator/rbq_gym/policy/rbq10/

# Real robot — pass the interface that reaches it
sudo ./bin-x86_64/rbq_low_level -p ../../../rbq_simulator/rbq_gym/policy/rbq10/ eth0
```

The application **requires** `-p`. Without it the program exits with an error.  
`networkInterface` is optional and defaults to `lo`, the interface the simulator
and the on-robot stack use.

## Run with simulation

1. From `RBQ/`, start the full stack:
   ```bash
   bash scripts/sim.bash --no-gui
   ```
2. In the **RBQ** app on the same PC — started there, the desktop app finds this simulator on its own: **Control** → **Auto Start** → `STAND`. See [Control home](/manual/gui/control-home).
3. From `rbq_sdk/cpp/example/`:
   ```bash
   sudo ./bin-x86_64/rbq_low_level -p ../../../rbq_simulator/rbq_gym/policy/rbq10/
   ```

## Keyboard controls

| Key | Action |
|-----|--------|
| `q` | Quit |
| `z` | Go to **ground** posture (folding → ground, ~4.8 s) |
| `x` | Go to **ready** posture (ground → folding → ready, ~2.8–5.6 s) |
| `c` | Start **Walk / Control** mode (loads policy from `-p`) |

Controls use raw terminal I/O (non-canonical, no echo) so each keypress is acted on immediately without pressing Enter.

## Policy directory

The `-p` directory must contain:

| File | Purpose |
|------|---------|
| `info.json` | Policy hyper-parameters (`run_name`, `policy_dt`, `action_scale`, stiffness/damping, observation/action sizes, normalization scales, default joint angles, command ranges) |
| `policy.onnx` | ONNX model exported from the training framework |

Supported policy names (from `info.json` `run_name`):

| Name | Observation vector | Notes |
|------|-------------------|-------|
| `rbq10` | gyro, proj_grav, command, dof_pos, dof_vel, action | Single-frame |
| `rbq10_trot` | gyro, proj_grav, command, 4×dof_pos history (0,2,4,6), 4×dof_vel history, action×2, added_mass | 7-frame history; decimation 5 |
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

Joints are indexed 0–11 in the order:

`HR` (hind-right): `HRR(0)`, `HRP(1)`, `HRK(2)` →  
`HL` (hind-left): `HLR(3)`, `HLP(4)`, `HLK(5)` →  
`FR` (front-right): `FRR(6)`, `FRP(7)`, `FRK(8)` →  
`FL` (front-left): `FLR(9)`, `FLP(10)`, `FLK(11)`

## Key implementation notes

- **RT thread**: When running as root, `rbq_sdk::Thread::generate_rt_thread` is used for SCHED_FIFO scheduling. Without root the example falls back to a standard `std::thread`.
- **Ownership**: `JointOwnershipCmd_` is published once when transitioning into Motion or Control state, claiming all 12 joints for owner slot `20` (the `…/_20` topics). There is no priority between owners — the last ownership command for a joint wins. When a joint changes owner, its `vel` starts at `0` until the new owner sends its own reference. An emergency stop takes every joint back to the robot and sets `vel` to `0`. Ownership requests that arrive while the stop runs (about 5 s) are ignored — send the request again after it.
- **Reference watch**: once a slot holds the legs, the robot expects a `MotionRef_` from it at least every **0.5 s**. If none comes — none after the ownership command, or none since the last one because the program stopped, crashed or lost the link — the robot does an emergency stop (the same damped sit as a fall) and writes the slot to the system log. Quitting the example (`q`) stops the references, so the robot sits 0.5 s later; a sit command clears the stop. Run low-level control on the robot PC or over a cable — a Wi-Fi gap longer than 0.5 s stops the robot too. A slot that holds only wheels gets them taken back instead (velocity and torque `0`).
- **Posture detection**: `goToMotionReady()` checks the four hip-pitch angles against 60° to decide whether the robot is currently grounded (folded), and inserts a folding step if needed.
- **Decimation**: The policy runs every 5th control tick (100 Hz from a 500 Hz loop), matching the `policy_dt` in `info.json`.

## Troubleshooting

| Problem | Likely cause |
|---------|-------------|
| No motion / topics silent | Stack not running or wrong network interface |
| `Policy, PolicyParams not loaded` | `-p` path wrong, `info.json` missing/invalid, or `policy.onnx` missing |
| `Thread deadline … over!` | System too loaded for 2 ms period — run with sudo (RT thread) or reduce load |
| `apt authentication errors` | Unrelated host GPG issue; fix separately |
| Robot sits down about 0.5 s after taking ownership; system log `sent no MotionRef since taking ownership` | References do not reach the robot — the `ref/motion` and `cmd/motion/owner` topics use different slot numbers, or the reference loop starts more than 0.5 s after the ownership command |

## See also

- [High Level Command](/software/sdk/cpp/high-level)
- [C++ SDK Overview](/software/sdk/cpp/overview)
- [Concept — Low level / LV0](/software/concept)
