---
layout: doc
outline: deep
---

# Isaac Lab

## Introduction

An **Isaac Lab** (Isaac Sim) based training environment for RBQ10 quadruped locomotion.  
It provides a high-fidelity simulation that enables training, replaying, and exporting policies for real-robot deployment.

### System requirements

| Item | Requirement |
|------|-------------|
| OS | Ubuntu 22.04 (x86_64) |
| GPU | CUDA-capable NVIDIA GPU |
| Disk | Minimum **80 GB**, recommended **120 GB+** (includes Isaac Sim / Isaac Lab / Conda / cache) |
| Network | Required for initial setup (large downloads: `wget`, `git clone`, `pip`) |

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE — Version pins</p>
<p>Check <strong><code>dependencies.yaml</code></strong> and <strong><code>scripts/setup.bash</code></strong> for the exact version requirements before installing.</p>
</div>
</div>

### Workflow

**Setup → Train → Play → Deploy**

| Step | Description |
|------|-------------|
| **Setup** | Install Isaac Sim, Isaac Lab, Conda, and dependencies via `setup.bash` |
| **Train** | Train the `rbq10` task |
| **Play** | Replay and verify the policy with `rbq10_play` |
| **Deploy** | Export artifacts (`policy.onnx`, `info.json`) and run on the robot |

| Isaac Sim | MuJoCo |
|:-:|:-:|
| <img src='/images/software/rbq-lab.png' alt='RBQ Lab overview' style="display:block;margin:0 auto;width:90%;max-width:100%;height:auto;" /> | <img src='/images/software/mujoco.png' alt='MuJoCo' style="display:block;margin:0 auto;width:100%;height:auto;" /> |

## Setup

Navigate to the `rbq_lab` directory inside the `RBQ` repository:

```bash
cd <workspace>/rbq_simulator/rbq_lab
```

Run the setup script:

```bash
bash scripts/setup.bash
```

This installs Isaac Sim, Isaac Lab, Conda, and all Python dependencies.

## Train

```bash
bash scripts/train.bash
```

Default task: **`rbq10`**. Training logs are stored under `logs/rsl_rl/<experiment_name>/`.

Key options (pass via `train.py`, or edit inside `scripts/train.bash`):

| Option | Description |
|--------|-------------|
| `--task` | Task name (default: `rbq10`) |
| `--num_envs` | Number of parallel environments |
| `--headless` | Disable GUI |
| `--resume` | Resume from checkpoint |
| `--checkpoint` | Specific checkpoint path |
| `--max_iterations` | Training iteration limit |

Full option list: `bash scripts/python.bash rbq_lab/train.py --help`

| Train RBQ-Lab |
|:-:|
| <img src='/images/software/train-rbq-lab.png' alt='Train example' style="display:block;margin:0 auto;width:90%;height:auto;" /> |

## Play

Replay and verify the trained policy:

```bash
bash scripts/play.bash
```

Default task: **`rbq10_play`**. Specify the model checkpoint explicitly for reproducibility:

```bash
# Edit scripts/play.bash to add --checkpoint <path/to/model_*.pt>
```

Key options:

| Option | Description |
|--------|-------------|
| `--checkpoint` | Path to `.pt` checkpoint |
| `--use_pretrained_checkpoint` | Use bundled pre-trained policy |
| `--real-time` | Run at real-time speed |
| `--video` | Record video |

Full option list: `bash scripts/python.bash rbq_lab/play.py --help`

| Play RBQ-Lab |
|:-:|
| <iframe width="640" height="360" src="https://www.youtube.com/embed/WhmFiZILTlA" title="RBQ-Lab play" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share" referrerpolicy="strict-origin-when-cross-origin" allowfullscreen></iframe> |

## Deploy

After Play, the export artifacts are generated under `logs/<experiment_name>/exported/`:

```
logs/<experiment_name>/exported/
├── policy.jit
├── policy.onnx
└── info.json
```

Pre-trained policies are also available at:

```
rbq_simulator/rbq_lab/policy/rbq10/
├── info.json
└── policy.onnx
```

To evaluate and deploy to the real robot, see [Low Level (RL Policy)](/software/sdk/cpp/low-level).

## Directory structure

```
rbq_simulator/rbq_lab/
├── rbq_lab/
│   ├── envs/
│   │   ├── base/
│   │   │   ├── base_task.py
│   │   │   └── base_task_cfg.py
│   │   └── rbq10/
│   │       ├── env.py, env_cfg.py, env_mdp.py
│   │       ├── rbq10.py
│   │       └── rsl_rl_ppo_cfg.py
│   ├── play.py
│   ├── train.py
│   └── utils/
│       ├── camera.py, cli_args.py, keyboard.py
│       ├── marker.py, math.py, rough.py
├── policy/
│   └── rbq10/
│       ├── info.json
│       └── policy.onnx
├── scripts/
│   ├── setup.bash, train.bash, play.bash
│   ├── activate.bash, clear.bash, configure.bash
│   ├── isaacsim.bash, python.bash
├── dependencies.yaml
└── setup.py
```

**Notes:**
- USD and other assets: place under `resources/` (referenced via `LAB_ASSET_DIR`).
- Training logs: `logs/rsl_rl/<experiment_name>/`
- Cleanup: `bash scripts/clear.bash` (removes `*.egg-info`, `__pycache__`, and optionally `logs/`)

## Adding a new environment

1. Add a new environment folder under `rbq_lab/envs/`.
2. Create `env.py`, `env_cfg.py`, `env_mdp.py`, and `rsl_rl_ppo_cfg.py` for the new task.
3. Add robot/environment assets (USD, etc.) under `resources/` and reference via `LAB_ASSET_DIR`.
4. Register the environment in `rbq_lab/envs/__init__.py`.
5. Run training with a small `num_envs` first to validate asset paths, observation/action sizes, and reward definitions.

## See also

- [Isaac Gym](/software/simulator/rbq-gym) — Isaac Gym training environment
- [Low Level (RL Policy)](/software/sdk/cpp/low-level) — deploy trained policy
- [Simulator overview](/software/simulator/overview)
