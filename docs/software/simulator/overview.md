---
layout: doc
outline: deep
---

# RBQ Simulator

The RBQ open-source package ships several simulators that fall into two groups with **different purposes**:

- **Open-source physics simulators** — [MuJoCo](/software/simulator/mujoco), [Gazebo](/software/simulator/gazebo) and [Isaac Sim](/software/simulator/isaac-sim) run the **full RBQ software stack** against a simulation, so you can develop and test robot software without hardware.
- **Reinforcement-learning training environments** — [Isaac Gym](/software/simulator/rbq-gym) and [Isaac Lab](/software/simulator/rbq-lab) let you **train a locomotion policy** and **deploy it** to the real robot.

## Simulators

| Simulator | Engine | Package path | Purpose |
|-----------|--------|-------------|---------|
| **MuJoCo** | MuJoCo | `rbq_simulator/rbq_mujoco/` | Run the full RBQ stack in simulation |
| **Gazebo** | Ignition Gazebo (Fortress) | `rbq_simulator/rbq_gazebo/` | Run the full RBQ stack in simulation |
| **Isaac Sim** | Isaac Sim 5.1 | `rbq_simulator/rbq_sim/` | Run the full RBQ stack in simulation |
| **Isaac Gym** | IsaacGym (Preview 4) | `rbq_simulator/rbq_gym/` | RL training — fast parallel training |
| **Isaac Lab** | Isaac Sim / Isaac Lab | `rbq_simulator/rbq_lab/` | RL training — high-fidelity simulation |

MuJoCo, Gazebo and Isaac Sim support two robot variants — the RBQ quadruped (default) and the
wheeled RBQ (`--wheel`, 12 leg joints + 4 driven wheels). Pass the same variant to the RBQ
stack with `scripts/sim.bash -r wheel` so Motion drives the wheels too.

LiDAR is opt-in in MuJoCo, Gazebo and Isaac Sim, with the same flags — `--livox` (Livox Mid-360 x2, front / rear) or
`--ouster` (Ouster OS1 x1, rear deck). With no flag the robot carries no LiDAR. MuJoCo's `--ouster` draws the housing only.

## How it works (MuJoCo / Gazebo / Isaac Sim)

<img src="/images/software/simulator-architecture.en.svg" alt="Simulator and RBQ software stack" style="width: 100%">

- The simulator and the RBQ software stack run on the same PC and talk over **DDS** (domain 0, loopback). The robot software runs unchanged, as on the real robot.
- The simulator sends the robot's state (joints, IMU, contacts), camera images and LiDAR clouds; the RBQ software stack sends back its commands to the joints.
- If those commands stop for 0.2 s of simulation time, for example because the software stack was closed, the legs and wheels keep only damping and the robot sinks to the ground, as on a CAN FD robot. [Auto Start](/manual/gui/control-home#auto-start) brings it back.
- Drive the robot from the web UI (`http://127.0.0.1:8080`); ROS 2 nodes read the robot's topics directly.

Run instructions are on each page: [MuJoCo](/software/simulator/mujoco#run), [Gazebo](/software/simulator/gazebo#run), [Isaac Sim](/software/simulator/isaac-sim#run).

## Training & deploying a policy (Isaac Gym / Isaac Lab)

The RL environments follow the same **Train → Play → Deploy** pipeline:

<img src="/images/software/rl-pipeline.en.svg" alt="Train → Play → Sim2Sim → Deploy" style="width: 100%">

After training, the `policy.onnx` and `info.json` artifacts are loaded by `rbq_low_level` for on-robot execution.

## Repository structure

All simulator code lives under `rbq_simulator/`:

```
RBQ/
└── rbq_simulator/
    ├── rbq_mujoco/        # MuJoCo simulator (full-stack)
    ├── rbq_gazebo/        # Ignition Gazebo simulator (full-stack + ROS 2 bridge)
    ├── rbq_sim/           # Isaac Sim simulator (full-stack)
    ├── rbq_gym/           # Isaac Gym RL environment
    └── rbq_lab/           # Isaac Lab RL environment
```

## Next steps

- [MuJoCo →](/software/simulator/mujoco) — run the full stack in MuJoCo
- [Gazebo →](/software/simulator/gazebo) — run the full stack in Gazebo
- [Isaac Sim →](/software/simulator/isaac-sim) — run the full stack in Isaac Sim
- [Isaac Gym →](/software/simulator/rbq-gym) — Isaac Gym training guide
- [Isaac Lab →](/software/simulator/rbq-lab) — Isaac Lab training guide
- [Low Level (RL Policy) →](/software/sdk/cpp/low-level) — deploy a trained policy to the real robot
