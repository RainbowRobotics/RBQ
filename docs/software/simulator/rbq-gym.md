---
layout: doc
outline: deep
---

# Isaac Gym

## Introduction

**Open-source Isaac Gym training environment for the RBQ robot**

This guide explains how to **train** a locomotion policy for the RBQ robot in **IsaacGym**, **evaluate** it, and **deploy** it to the real robot.

### Requirements

| Item | Requirement |
|------|-------------|
| OS | Ubuntu 22.04 (x86_64) |
| CPU | Intel Core i7 12th Gen or equivalent |
| RAM | 16 GB |
| Storage | 25 GB free |
| GPU | NVIDIA RTX 4080 or equivalent |

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE — GPU Compatibility</p>
<p>Isaac Gym does <strong>not</strong> support NVIDIA RTX 50 series (Blackwell) GPUs. Use RTX 40 series or earlier.</p>
</div>
</div>

### Workflow

**Train → Play → Sim2Sim → Deploy**

| Step | Description |
|------|-------------|
| **Train** | IsaacGym + PPO — policy that maximizes designed rewards |
| **Play** | Verify the trained policy inside IsaacGym |
| **Sim2Sim** | Re-evaluate in MuJoCo via `rbq_low_level` |
| **Deploy** | Run on the real robot |

| Isaac Gym | MuJoCo |
|:-:|:-:|
| <img src="/images/software/play-gym.png" alt="Isaac Gym" width="500"> | <img src="/images/software/mujoco.png" alt="MuJoCo" width="500"> |

## Setup

Navigate to the `rbq_gym` directory inside the `RBQ` repository:

```bash
cd <workspace>/rbq_simulator/rbq_gym
```

Run the environment setup script:

```bash
bash scripts/setup.bash
```

## Train

```bash
bash scripts/train.bash
```

- Add `--headless` to disable the rendering window (faster training).

| Train RBQ10 |
|:-:|
![Isaac Gym Train](/images/software/rbq-gym-train.png)

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">TIP</p>
<p>After training starts, press <code>v</code> to pause rendering and improve performance. You can re-enable it later to monitor progress.</p>
</div>
</div>

## Play

Verify the trained policy:

```bash
bash scripts/play.bash
```

Options:
- `--sim_device=cpu` — run on CPU instead of GPU.
- `--load_run <name>` — specify a particular experiment run.
- `--checkpoint <n>` — load a specific model iteration.

By default, the last model of the last run is loaded.

| Play RBQ10 |
|:-:|
| <iframe width="640" height="360" src="https://www.youtube.com/embed/etz9eHJPk8U?si=A-b4YkwapLDnWCTD" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share" referrerpolicy="strict-origin-when-cross-origin" allowfullscreen></iframe> |

## Sim2Sim & Deploy

After training, use the exported `policy.onnx` and `info.json` artifacts.  
See [Low Level (RL Policy)](/software/sdk/cpp/low-level) for the full MuJoCo evaluation and real-robot deployment workflow.

Pre-trained policies are located at:

```
rbq_simulator/rbq_gym/policy/rbq10/
├── info.json
└── policy.onnx
```

## Directory structure

```
rbq_simulator/rbq_gym/
├── rbq_gym/
│   ├── envs/
│   │   ├── base/
│   │   │   ├── base_config.py
│   │   │   ├── base_task.py
│   │   │   ├── rbquad_config.py
│   │   │   └── rbquad_env.py
│   │   └── rbq10/
│   │       ├── rbq10_config.py
│   │       ├── rbq10_env.py
│   │       └── rewards.py
│   ├── model_test.py
│   ├── play.py
│   ├── train.py
│   └── utils/
│       ├── helpers.py, keyboard.py, logger.py,
│       ├── math.py, task_registry.py, terrain.py
├── policy/
│   └── rbq10/
│       ├── info.json
│       └── policy.onnx
├── scripts/
│   ├── setup.bash, train.bash, play.bash
│   ├── activate.bash, clear.bash, configure.bash
├── dependencies.yaml
└── setup.py
```

## Adding a new environment

1. Add a new folder to `rbq_gym/envs/` with `<env>_config.py` (inherit from existing configs).
2. If adding a new robot: add assets to `resources/`, configure asset path, body names, default joint positions, and PD gains in the config.
3. Implement the environment in `<env>_env.py` (inherit from an existing env, override reward functions as needed).
4. Register the environment in `rbq_gym/envs/__init__.py`.
5. Tune parameters. To disable a reward, set its scale to `0` — do not modify other environments.

## See also

- [Isaac Lab](/software/simulator/rbq-lab) — Isaac Lab training environment
- [Low Level (RL Policy)](/software/sdk/cpp/low-level) — deploy trained policy
- [Simulator overview](/software/simulator/overview)
