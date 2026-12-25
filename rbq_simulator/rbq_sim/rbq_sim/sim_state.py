"""Build SimInfo_ from the Isaac scene (robot + IMU + contact sensors).

Field/frame conventions, matching rbq_lab's ArticulationData usage:
  - imu.orientation        : IMU quat (world), Isaac order (w, x, y, z) == wire order
  - imu.angular_velocity   : body-frame gyro from the Imu sensor (imu.data.ang_vel_b)
  - imu.linear_acceleration: body-frame specific force from the Imu sensor (imu.data.lin_acc_b);
                             ImuCfg default gravity_bias makes this ~+9.81 z at rest, as the
                             Motion estimator expects (do NOT differentiate pose)
  - leg_joint[12]          : pos/vel/torque in model (wire) order
  - whl_joint[4]           : wheeled RBQ only — model indices 12..15, [HR, HL, FR, FL]
  - body_task              : ground-truth root pos/vel/quat/omega (world) — GUI telemetry
  - leg_contact[4]         : foot (or wheel) contact force (world) in order [RR, RL, FR, FL] = [HR, HL, FR, FL]
"""

import torch

from rbq_sim.idl._sim_idl import SimInfo_

CONTACT_FORCE_THRESHOLD = 1.0  # N, for the boolean `active` flag


def build_siminfo(info: SimInfo_, robot, imu, contact, sim2model, foot_ids, tau_model) -> SimInfo_:
    """Fill `info` in place for env 0 (reused every tick — building the nested dataclass is not free).

    sim2model maps wire(model) joint index -> articulation(sim) index (12 legs, then the wheels if any);
    foot_ids are the contact-sensor body indices for [HR, HL, FR, FL] feet (wheels on the wheeled RBQ);
    tau_model is the bridge's last commanded PD torque (model order) — published as the joint
    torque to match MuJoCo/Gazebo (the clamped commanded torque, not post-actuator applied).
    """
    rd = robot.data
    n = len(sim2model)
    # One device->host copy for everything (each .tolist() on its own is a separate sync).
    v = torch.cat((
        imu.data.quat_w[0],                         # 0:4   (w, x, y, z)
        imu.data.ang_vel_b[0],                      # 4:7   body-frame gyro
        imu.data.lin_acc_b[0],                      # 7:10  body-frame specific force (incl. gravity bias)
        rd.root_link_pos_w[0],                      # 10:13 ground-truth body, world
        rd.root_link_lin_vel_w[0],                  # 13:16
        rd.root_link_ang_vel_w[0],                  # 16:19
        rd.root_link_quat_w[0],                     # 19:23
        contact.data.net_forces_w[0][foot_ids].reshape(-1),  # 23:35 feet [HR, HL, FR, FL], world
        rd.joint_pos[0][sim2model],                 # J:J+n      model (wire) order, J = 35
        rd.joint_vel[0][sim2model],                 # J+n:J+2n
        tau_model,                                  # J+2n:J+3n  bridge's commanded clamped torque
    )).tolist()
    q, dq, tau = v[35:35 + n], v[35 + n:35 + 2 * n], v[35 + 2 * n:35 + 3 * n]

    # --- IMU (from the Imu sensor) ---
    o, g, a = info.imu.orientation, info.imu.angular_velocity, info.imu.linear_acceleration
    o.w, o.x, o.y, o.z = v[0:4]
    g.x, g.y, g.z = v[4:7]
    a.x, a.y, a.z = v[7:10]

    # --- Leg joints, then wheels (model/wire order) ---
    joints = list(info.leg_joint) + list(info.whl_joint[:n - len(info.leg_joint)])
    for k, j in enumerate(joints):
        j.pos, j.vel, j.torque = q[k], dq[k], tau[k]

    # --- Body task (ground-truth, world) ---
    info.body_task.pos = v[10:13]
    info.body_task.vel = v[13:16]
    info.body_task.omega = v[16:19]
    info.body_task.quat = v[19:23]

    # --- Foot contacts (world), order [RR, RL, FR, FL] = [HR, HL, FR, FL] ---
    for k, c in enumerate(info.leg_contact):
        f = v[23 + 3 * k:26 + 3 * k]
        c.force = f
        c.active = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) > (CONTACT_FORCE_THRESHOLD ** 2)

    return info
