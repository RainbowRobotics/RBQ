"""RBQ10 articulation config + joint-order mapping for the integration sim.

Single source of truth = rbq_lab's RBQ10_URDF_CFG (same URDF, actuators, init pose), so the
Isaac model stays consistent with the RL trainer. The wheeled RBQ (`wheel=True`) swaps in
resources/urdf/rbq10_wheel.urdf and adds the four wheel joints after the 12 leg joints.
"""

import copy
import os

import torch
from isaaclab.actuators import ImplicitActuatorCfg

from rbq_lab import LAB_ASSET_DIR
from rbq_lab.envs.rbq10.rbq10 import RBQ10_LEG_JOINT, RBQ10_URDF_CFG

# Wheeled RBQ: same leg joints + one wheel per leg, wire order = MotionRef_/SimInfo_ whl_joint[HR, HL, FR, FL].
WHEEL_URDF = os.path.join(LAB_ASSET_DIR, "urdf", "rbq10_wheel.urdf")
WHEEL_JOINT = ["joint_HRW", "joint_HLW", "joint_FRW", "joint_FLW"]
WHEEL_SIT_KNEE = -2.78   # folded-sit knee of the wheel model (rbq_mujoco / rbq_gazebo wheel spec)
# Wheel bottom sits ~5 cm below the quadruped's foot sphere in the sitting pose: spawn that much higher.
WHEEL_SPAWN_LIFT = 0.05

# Sitting spawn/hold pose — the SAME pose every reference sim spawns and pre-Motion holds
# (rbq_mujoco, rbq_gazebo). Keeping this identical matters: Motion's
# go_to_motion_ready uses is_grounded = all(pitch > 60deg) to pick the sit->stand sequence, so
# the standing-ready RL init pose (46.5deg) would take a different handover branch.
SIT_SPAWN_Z = 0.30  # empty-world spawn height (same as rbq_gazebo)
SIT_JOINT_POS = {
    "joint0_HRR": -0.59341195, "joint1_HRP": 1.13446401, "joint2_HRK": -2.79252680,
    "joint3_HLR": 0.59341195, "joint4_HLP": 1.13446401, "joint5_HLK": -2.79252680,
    "joint6_FRR": -0.59341195, "joint7_FRP": 1.13446401, "joint8_FRK": -2.79252680,
    "joint9_FLR": 0.59341195, "joint10_FLP": 1.13446401, "joint11_FLK": -2.79252680,
}


def make_robot_cfg(prim_path: str = "/World/Robot", effort_mode: bool = True, wheel: bool = False):
    """Articulation cfg for rbq_sim, derived from rbq_lab's single-source RBQ10_URDF_CFG.

    Two rbq_sim-specific overrides vs rbq_lab's training cfg:
      1. init_state -> the sitting spawn/hold pose (matches MuJoCo/Gazebo; see SIT_JOINT_POS).
      2. effort_mode (default): actuator stiffness/damping -> 0 so the only PD is the MotionRef_
         kp/kd applied per-step via set_joint_effort_target. rbq_lab's stiffness (123/127) is for
         RL position-target training and must NOT drive the integration sim (double PD).
    wheel: the wheeled RBQ — wheel URDF, knees at WHEEL_SIT_KNEE, plus a torque-only wheel actuator
    (MuJoCo wheel class: armature 0.001238336, motor <= 40 Nm).
    """
    cfg = copy.deepcopy(RBQ10_URDF_CFG)
    cfg.prim_path = prim_path
    cfg.init_state.pos = (0.0, 0.0, SIT_SPAWN_Z)
    cfg.init_state.joint_pos = dict(SIT_JOINT_POS)
    if effort_mode:
        for actuator in cfg.actuators.values():
            actuator.stiffness = 0.0
            actuator.damping = 0.0
    if wheel:
        cfg.spawn.asset_path = WHEEL_URDF
        for name in cfg.init_state.joint_pos:
            if name.endswith("K"):
                cfg.init_state.joint_pos[name] = WHEEL_SIT_KNEE
        cfg.init_state.joint_pos.update({name: 0.0 for name in WHEEL_JOINT})
        cfg.actuators["wheels"] = ImplicitActuatorCfg(
            joint_names_expr=WHEEL_JOINT,
            stiffness=0.0,
            damping=0.0,
            velocity_limit=300.0,
            effort_limit=40.0,
            friction=0.0,
            armature=0.001238336,
        )
    return cfg


def compute_joint_order(robot, wheel: bool = False):
    """Map Isaac articulation order (sim) <-> canonical wire order (model = RBQ10_LEG_JOINT [+ WHEEL_JOINT]).

    Isaac does not guarantee URDF declaration order, so never assume identity. Mirrors
    rbq_lab env.set_joint_order(): index sim tensors with sim2model to get model/wire order,
    and target tensors with model2sim to apply back to the articulation.
    """
    sim2model = torch.as_tensor(
        robot.find_joints(RBQ10_LEG_JOINT + (WHEEL_JOINT if wheel else []), preserve_order=True)[0],
        device=robot.device,
        dtype=torch.long,
    )
    model2sim = torch.empty_like(sim2model)
    model2sim[sim2model] = torch.arange(len(sim2model), device=robot.device, dtype=torch.long)
    return sim2model, model2sim
