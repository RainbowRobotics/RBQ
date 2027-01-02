---
layout: doc
outline: deep
---

# Arm Control — Python Example

[C++](/software/sdk/cpp/arm) · **Python**

**Source**: `rbq_sdk/python/example/arm/`

Python port of the C++ [Arm Control](/software/sdk/cpp/arm). Controls the **RBA-1 arm** on an RBQ from an external app. The examples are numbered in the order to try them; each does one thing and exits, and each starts the arm itself when it is not running (`arm_helper.py`).

| Example | Level | What it does |
|---------|-------|--------------|
| `00_arm_help.py` | — | Prints the SDK version and where it is installed from, then lists the examples and how to run them |
| `01_arm_state.py` | State | Prints the state of the arm joints and the end effector twice a second. Sends nothing |
| `02_arm_power.py` | Setup | Starts the arm, prints its status, takes its joints back from a joint-level app, or stops the arm (arm emergency stop) and clears the stop |
| `03_arm_gripper.py` | Lv1 | Opens or closes the gripper for a while, then stops it |
| `04_arm_move_j.py` | Lv1 (joint space) | `MoveJ` to a built-in pose, or to joint angles — all six joints or one, to the angles or by them |
| `05_arm_move_l.py` | Lv1 (task space) | `MoveL` to a position, `RotateL` to an orientation, or both; or a short sequence of relative moves |
| `06_arm_high_level.py` | Lv1 (task space) | Drives the end effector with a gamepad on this PC |
| `07_arm_low_level.py` | Lv0 (joint level) | Takes the six arm joints from **app slot 22**, streams joint references at 500 Hz and gives them back. For your own FK / IK, change `Controller` (`start`, `update`) in [`my_arm.py`](#your-algorithm) |
| `08_arm_torque.py` | Lv0 (torque) | Takes the six arm joints and sends joint torques at 500 Hz: gravity compensation and a spring toward the start pose |

Arguments, output, commands, codes and joint-level rules are the same as in the [C++ version](/software/sdk/cpp/arm).

::: warning
The arm moves fast enough to hurt. Keep people out of its reach, start with small moves, and keep the remote E-Stop at hand.
:::

## Prerequisites

- **`rbq_sdk_py` installed.** On a PC that never had it, follow [Python SDK Overview](/software/sdk/python/overview). Otherwise check it:

  ```bash
  python3 -c "import rbq_sdk_py.arm as a; print(a.__file__)"
  ```

  If it fails, or prints a path outside this repository, install it again:

  ```bash
  cd ~/RBQ/rbq_sdk/python     # ~/RBQ: where you cloned this repository
  pip install -e .
  ```
- The robot stack running — the simulator on this PC, or a robot this PC reaches.
- **An RBQ with the RBA-1 arm**, standing. In the simulator start it with `bash scripts/sim.bash --robot rba-1`, then **Auto Start → STAND** in the web UI.

## Run

Every example takes the target first — `sim` (`-s`) or nothing for the simulator on this PC, `robot` (`-r`) for the robot at `192.168.0.10`. See [Build](/software/sdk/cpp/arm#build) for the details. `00_arm_help.py` lists the examples, and every example prints its full description with `-h`. Keep `01_arm_state.py` open in its own terminal while you run the others.

```bash
cd ~/RBQ/rbq_sdk/python/example/arm      # ~/RBQ: where you cloned this repository

python3 01_arm_state.py sim
python3 02_arm_power.py sim                     # on | status | release | estop | clear
python3 03_arm_gripper.py sim 1                 # 0 open / 1 close, [seconds]
python3 04_arm_move_j.py sim home               # 0 home, 1 ready, 2 straight, 3 pickup
python3 04_arm_move_j.py sim J1 120 2           # or joint angles: [abs|rel] <J0 .. J5> | J<n> <deg>, [seconds | vel= acc=]
python3 05_arm_move_l.py sim                    # demo
python3 05_arm_move_l.py sim pos 0.80 0 0.20 3  # [abs|rel] pos <x y z> | ori <roll pitch yaw> | pose <x y z roll pitch yaw>
python3 06_arm_high_level.py sim                # gamepad on this PC, [fast] [joystick]
python3 07_arm_low_level.py sim 0 20 4          # J0 20 deg out and back in 4 s
python3 08_arm_torque.py sim 0 30               # torque control: gravity only for 30 s, [stiffness] [seconds]
```

Each argument is described in the C++ version: [Arm state](/software/sdk/cpp/arm#state),
[Start the arm](/software/sdk/cpp/arm#power), [Gripper](/software/sdk/cpp/arm#gripper),
[Joint-space move](/software/sdk/cpp/arm#move-j), [Task-space move](/software/sdk/cpp/arm#move-l),
[Gamepad task-space control](/software/sdk/cpp/arm#high-level), [Joint-level control](/software/sdk/cpp/arm#low-level), [Torque control](/software/sdk/cpp/arm#torque). `01_arm_state.py` leaves out the temperature column.

## Your own algorithm {#your-algorithm}

`my_arm.py` is the file for your own FK / IK or planner. It sits next to the examples, so it finds `arm_helper.py`; change it as you like. As in the [C++ version](/software/sdk/cpp/arm#low-level), you change only `Controller`; the rest of the file starts the arm, calls `Controller` every tick, sends what it returns, and hands the joints back. It first moves the arm to `Ready`, so the start pose is Ready. As shipped, `Controller` moves every joint ±10° around the start pose on a sine (period 4 s) twice and ends where it started, after 8 s. Run with a gamepad, it jogs the joints with the sticks instead (see [Gamepad](#gamepad)). Run with `torque`, it moves the same sine by torque (see [Joint command and torque reference](#my-arm-torque)).

`start(s, arm)` runs once after the joints are taken. `update(t, s, pad, cmd, arm)` runs every tick: set `cmd.q` to the six joint references [rad] ([Joint command](#my-arm-torque)), and return `False` to end. `pad` is the gamepad now ([Gamepad](#gamepad)).

1. **Put your algorithm** in `Controller`, between `>>> YOUR ALGORITHM` and `<<< YOUR ALGORITHM`. This one moves the end effector 5 cm up and back down in 8 s with your own FK and IK from `my_kinematics.py`:

   ```python
   import math

   from my_kinematics import my_fk, my_ik  # your own: my_fk(q) -> [x, y, z], my_ik([x, y, z], seed) -> q, or None when out of reach


   class Controller:
       T = 8.0

       def __init__(self):
           self.p0 = None      # end-effector position at the start
           self.q_last = None  # last joint references - the seed of the next IK

       def start(self, s, arm):
           self.q_last = list(s.q_ref)
           self.p0 = my_fk(s.q_ref)

       def update(self, t, s, pad, cmd, arm):
           if t > self.T:
               return False

           # >>> YOUR ALGORITHM: the end effector 5 cm up and back down in T seconds
           lift = 0.05 * 0.5 * (1.0 - math.cos(2.0 * math.pi * t / self.T))
           q = my_ik([self.p0[0], self.p0[1], self.p0[2] + lift], self.q_last)
           if q is not None:  # None: out of reach - stay where it is
               self.q_last = list(q)
           cmd.q = list(self.q_last)
           # <<< YOUR ALGORITHM
           return True
   ```

2. **Run it in the simulator first:**

   ```bash
   cd ~/RBQ/rbq_sdk/python/example/arm
   python3 my_arm.py sim
   ```

To add another program of your own, put its `.py` file in the same folder, so that it finds `arm_helper.py`.

`s` has the same fields as in C++, in Python names: `q`, `dq`, `torque`, `q_ref`, `kp`, `kd`, `owner`, `gripper`, `ee_pos`, `ee_rpy`, `ee_valid`, `gravity`, `gravity_valid`. The [rules for your own algorithm](/software/sdk/cpp/arm#low-level) are the same.

`arm` has the same calls in Python names: `arm.set_gains(kp, kd)` ([Gains](/software/sdk/cpp/arm#lv0-gains)), `arm.send(q, vel, torque)`, `arm.send_torque(torque, kd)` ([Torque mode](/software/sdk/cpp/arm#torque)) and `arm.gripper("open")`. Gains are lists of six:

```python
def start(self, s, arm):
    arm.set_gains([0.5 * k for k in s.kp], s.kd)  # half as stiff
    self.q0 = list(s.q_ref)
```

Python may not keep up with 500 Hz. If your `update` is slow, lower `RATE_HZ` at the top of the file, for example to `250`.

### Joint command and torque reference {#my-arm-torque}

Every tick `update` gets `cmd`, the joint command `main` sends: for each joint a position `q`, a velocity `dq`, a torque `tau` and the gains `kp`, `kd`. Each joint board turns it into a motor torque:

```text
motor torque = kp × (q − q_measured) + kd × (dq − dq_measured) + tau
```

Before each call `main` fills `cmd` in, so you change only what you need:

| Value | Filled in with | Every tick |
|-------|----------------|------------|
| `q` | The position sent last tick (the pose at the start, the first time) | No, it stays |
| `dq`, `tau` | `0` | Yes |
| `kp` | The arm's own: 2632 Nm/rad on `J0`, `J1`, 1190 on `J2`–`J5` | Yes |
| `kd` | The arm's own: 21 Nm·s/rad on `J0`, `J1`, 9.5 on `J2`–`J5` | Yes |

The three ways to use it below all follow the same sine; put one of them inside this loop, between `>>> YOUR ALGORITHM` and `<<< YOUR ALGORITHM`:

```python
T, amp = 4.0, math.radians(10.0)
w = 2.0 * math.pi / T
if t > 2 * T:
    return False
for i in range(ARM_JOINTS):
    q_des = self.q0[i] + amp * math.sin(w * t)  # target position [rad]
    dq_des = amp * w * math.cos(w * t)          # target velocity [rad/s]
    # one of 1, 2, 3 below
```

**1. Position control, no gravity compensation.** The joint board follows your position with its PD:

```python
cmd.q[i] = q_des
cmd.dq[i] = dq_des  # optional: the damping then works around the target velocity and the arm lags less
cmd.kp[i] = 1000.0  # your gains - leave these two lines out for the arm's own
cmd.kd[i] = 10.0
# cmd.tau stays 0
```

Gravity is held only by the error `kp` builds up, so the lower `kp`, the more the arm sags.

**2. Position control with gravity compensation.** The same, plus the gravity torque as a feed-forward:

```python
cmd.q[i] = q_des
cmd.dq[i] = dq_des
cmd.kp[i] = 300.0          # tau holds the arm against gravity, so a lower kp does not sag
cmd.kd[i] = 10.0
cmd.tau[i] = s.gravity[i]  # gravity torque as a feed-forward
```

The only new line is `tau`. As the feed-forward carries gravity, `kp` only pulls the joint back to the target, and you can lower the gains to make the arm soft without it sagging (impedance control).

**3. Torque control.** The joint board's position control is off, and the torque you send is all the joint gets:

```python
cmd.kp[i] = 0.0     # the joint board's position control off
cmd.kd[i] = 0.0
cmd.q[i] = s.q[i]   # not used with kp 0 - keeps the hand-back smooth
cmd.dq[i] = 0.0
cmd.tau[i] = s.gravity[i] + 300.0 * (q_des - s.q[i]) + 10.0 * (dq_des - s.dq[i])  # the whole torque is yours
```

Put any torque in `tau` - for example `s.gravity[i] + 5.0` for a fixed 5 Nm. `python3 my_arm.py sim torque` runs the shipped sine this way, with 300 Nm/rad and 10 Nm·s/rad on `J0`, `J1` and 150 and 5 on `J2`–`J5`.

| | `q`, `dq` | `kp`, `kd` | `tau` |
|--|-----------|------------|-------|
| 1. Position | Your target | Your gains, or the arm's | `0` |
| 2. Position + gravity compensation | Your target | Your gains | `s.gravity` |
| 3. Torque | `s.q`, `0` | `0` | Your torque, including `s.gravity` |

- `cmd` is per joint, so you can mix: in the loop, torque control on `J0` only and position control on the rest. A joint you leave alone keeps the pose it is in with the arm's gains.
- In torque control, leave `s.gravity` out and the arm falls, and with no damping term a joint keeps speeding up.
- Torque control in your program runs at 500 Hz across the network, so high gains get unstable sooner than on the joint board. For a plain soft arm, 2 is the better choice. In the simulator the shipped torque sine lags up to about 5° at the top of the swing and about 1° elsewhere.
- When `update` returns `False`, `main` puts the arm's gains back and hands the joints back where the arm is.
- To put a fixed torque on one joint without writing code, see [`08_arm_torque.py J<n> <Nm>`](/software/sdk/cpp/arm#torque).

### Gamepad {#gamepad}

As in the [C++ version](/software/sdk/cpp/arm#gamepad), `my_arm.py` reads a gamepad plugged into this PC when you name one and passes it to `update` as `pad`. As shipped, the sticks jog the joints, A / B close / open the gripper and BACK ends.

```bash
python3 my_arm.py sim joy                 # the first gamepad found (or $JOY)
python3 my_arm.py sim /dev/input/js1      # this one
```

![Logitech F710: sticks, buttons and the numbers the code uses](/images/software/logitech-f710-buttons.png)

`pad` has the same fields as in C++: `connected`, `lx`, `ly`, `rx`, `ry`, `held`, `pressed`, `axis`. The button numbers (`PAD_A` … `PAD_START`) and the axis numbers (`AXIS_LEFT_X` …) are in `arm_helper.py`:

```python
from arm_helper import PAD_BACK, PAD_LB

def update(self, t, s, pad, cmd, arm):
    if pad.pressed[PAD_BACK]:
        return False
    speed = 0.05 * (2.0 if pad.axis[5] > 0 else 1.0)  # [m/s], twice as fast with RT pressed
    if pad.held[PAD_LB]:                               # move only while LB is held
        self.p[0] += speed * pad.ly / RATE_HZ
        self.p[1] -= speed * pad.lx / RATE_HZ
        self.p[2] += speed * pad.ry / RATE_HZ
    q = my_ik(self.p, self.q_last)
    if q is not None:
        self.q_last = list(q)
    cmd.q = list(self.q_last)
    return True
```

## `ArmClient` {#arm-client}

The `ArmClient` calls, gains and speed are described in [ArmClient API](/software/sdk/python/arm-client).
