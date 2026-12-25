---
layout: doc
outline: deep
---

# ArmClient API

`ArmClient` controls the RBA-1 arm with request/response calls. The [Arm Control example](/software/sdk/cpp/arm) uses it in steps `02`–`05`.

## Calls {#calls}

`ArmClient` works like `SportClient`: a request/response service (`rt/api/arm/request`, `rt/api/arm/response`), and every call blocks until the robot answers. Examples `02`–`05` use it.

Angles are in radians and angular speeds in rad/s, as in `SportClient` and the arm topics. The examples take degrees on the command line and convert them before the call.

To try a call without writing code, run the test tool `./bin-x86_64/arm_cli [target]`. It is not one of the examples: type a command name such as `get_state`, `auto_start`, `go_ready`, `ee_up`, `gripper_open` or `estop` at the `>` prompt and it makes that call.

```cpp
#include <rbq_sdk/dds/ArmClient.hpp>
#include <rbq_sdk/dds/ChannelFactory.hpp>

rbq_sdk::ChannelFactory::Instance().Init(0, "lo");
rbq_sdk::ArmClient arm;
arm.AutoStart();
arm.Wait(30);                                 // until every arm axis is up (up to ~25 s)
arm.MoveJ(rbq_sdk::ARM_POSE_READY);
arm.Wait();                                   // until the arm has arrived
arm.MoveJ(1, 2.094f, 2.f);                    // J1 to 2.094 rad (120°) in 2 s
arm.Wait();
arm.MoveJ(rbq_sdk::ARM_POSE_READY);
arm.Wait();
arm.ControlStart();
arm.Wait();
arm.MoveL(0.80f, 0.f, 0.20f, rbq_sdk::ArmTaskSpeed{0.05f});   // no faster than 5 cm/s
arm.Wait();
```

| Method | Arguments | Does |
|--------|-----------|------|
| `AutoStart()` | — | Power-up sequence (axis init + reference streaming). Returns at once — `Wait()` until the arm is up |
| `MoveJ(pose)` | `ARM_POSE_*` name (see [section 4](/software/sdk/cpp/arm#move-j)) | Joint-space move to a built-in pose |
| `MoveJ(q, t)` / `MoveJ(q, speed)` | `std::array<float, 6>` [rad], 0.5 ≤ t ≤ 20 s or `ArmJointSpeed` | All six joints to these angles |
| `MoveJ(joint, q, t)` / `MoveJ(joint, q, speed)` | `0`–`5`, rad | One joint to this angle. The other joints stay |
| `MoveJDelta(dq, …)` / `MoveJDelta(joint, dq, …)` | as `MoveJ` | By these angles from where the joints are commanded now |
| `ControlStart()` | — | Task-space control on. Accepted in the Ready pose; the `MoveL*` calls need it |
| `MoveL(x, y, z, t)` / `MoveL(x, y, z, speed)` | m, 0.5 ≤ t ≤ 10 s or `ArmTaskSpeed` | End effector to a position. The orientation stays |
| `MoveL(x, y, z, roll, pitch, yaw, t)` / `(…, speed)` | m, rad | End effector to a position and orientation |
| `RotateL(roll, pitch, yaw, t)` / `(…, speed)` | rad | End effector to an orientation. The position stays |
| `MoveLDelta(dx, dy, dz, …)` / `MoveLDelta(dx, dy, dz, droll, dpitch, dyaw, …)` | m, rad; `t` or `speed` | End effector by this much, from where it is commanded now. The orientation stays unless given |
| `RotateLDelta(droll, dpitch, dyaw, …)` | rad; `t` or `speed` | End effector turned by this much. The position stays |
| `MoveLDelta(axis, m)` | `ARM_AXIS_X/Y/Z`, 0 < \|m\| ≤ 0.05 | End effector moved along one axis, in 0.3 s (a short jog) |
| `RotateLDelta(axis, rad)` | `ARM_AXIS_X/Y/Z` = roll/pitch/yaw, 0 < \|rad\| ≤ 0.26 (15°) | End effector turned about one axis, in 0.3 s |
| `GripperOpen()` / `GripperClose()` / `GripperStop()` | — | The gripper keeps pushing with the same force until `GripperStop()`, also once it holds an object or is fully open. A reversed call while it moves turns it right away |
| `ReleaseJoints()` | — | Gives every arm joint an app holds back to the arm controller |
| `Wait(seconds)` | default 15 s | Waits until the last `AutoStart`, `MoveJ`, `MoveL*` or `ControlStart` has finished. `0` when it has, otherwise one of `7103`–`7108` or `7110` below |
| `Stop()` | — | Stops the running `MoveJ` or `MoveL*` where the arm is. Always accepted |
| `EmergencyStop()` | — | Arm emergency stop (see [section 2](/software/sdk/cpp/arm#power)). Always accepted |
| `ClearEmergencyStop()` | — | Ends it. The arm holds the pose it sank to. Refused with `3205` while the robot's emergency stop is still running |
| `SetGains(kp, kd)` | `std::array<float, 6>` each, Nm/rad and Nm·s/rad | Joint gains for `MoveJ`, `MoveL*` and gamepad control (see [Gains](#gains)) |
| `ResetGains()` | — | Back to the default gains |
| `GetState(map)` | — | `arm_type`, `can_check`, `con_start`, `task_control`, `estop` (`1` during the arm emergency stop), `high_level` (`1` while external control is on, [section 6](/software/sdk/cpp/arm#high-level)), `motion` (`starting` / `moving` / `idle`), `result` (`none` / `running` / `done` / `canceled` / `collision` / `blocked` / `workspace` / `estop` / `start_failed`), `motion_time` (seconds of the last `MoveJ` by angles, `MoveL` or `RotateL`), `collision_joint` (`0`–`5`, `-1` none), `pose`, `joint_owner`, `sdk_slot`, `gains` (`default` / `custom`), `kp`, `kd`, `kp_default`, `kd_default` (`J0`–`J5`, comma-separated) (all strings) |

| Code | Meaning |
|------|---------|
| `0` | Accepted |
| `3204` | Parameter error (out of range, unknown pose name) |
| `3205` | Rejected: an app holds arm joints (section 7), or E-Stop is active |
| `3104` | No answer: Network not running, or the wrong target |
| `7101` | Busy: the arm is still moving or starting (`AutoStart`) — `Wait()` first |
| `7102` | Not ready: `MoveL*` while task-space control is off — `ControlStart()` from `Ready` first |
| `7103` | `Wait()`: the motion was stopped by `Stop()`, or cut off by an arm start from elsewhere (the app's arm start, another program's `AutoStart()`) |
| `7104` | `Wait()`: still moving when the time ran out |
| `7105` | `Wait()`: a joint move stopped at the collision torque limit (`collision_joint` names the joint) |
| `7106` | `Wait()`: a joint move did not start — its path would hit the body or a leg |
| `7107` | `Wait()`: a `MoveL*` stopped at the edge of the workspace |
| `7108` | The arm is in emergency stop — `ClearEmergencyStop()` first. `Wait()`: the emergency stop ended the motion |
| `7109` | The time given is too short: the move would go past the maximum speed. `motion_time` in `GetState` holds the shortest time this move needs |
| `7110` | `Wait()`: `AutoStart` did not bring every arm axis up — the robot's system log says why |

> A motion call returns as soon as the robot accepts the command. `Wait()` returns when the arm has arrived, and
> `Stop()` ends the motion early. A motion call sent while the arm is still moving is refused with `7101`.
> `AutoStart()` also returns at once. The robot then starts the arm axis by axis: a few seconds, and up to about 25 s when it
> has to switch the arm power on first. Until `Wait()` returns, the motion and gripper calls are refused with `7101`.

### Gains {#gains}

`SetGains(kp, kd)` sets the joint gains the arm controller uses for `MoveJ`, `MoveL*` and gamepad control ([section 6](/software/sdk/cpp/arm#high-level)) — six `kp` [Nm/rad] and six `kd` [Nm·s/rad], `J0` first:

```cpp
std::array<float, 6> kp = {2000.f, 2000.f, 900.f, 900.f, 900.f, 900.f};
std::array<float, 6> kd = {21.f, 21.f, 9.5f, 9.5f, 9.5f, 9.5f};
arm.SetGains(kp, kd);   // softer than the default
// ...
arm.ResetGains();       // back to the default
```

| | `J0`, `J1` | `J2`–`J5` |
|---|---|---|
| Default `kp` [Nm/rad] | 2632 | 1190 |
| `kp` accepted | 263–3947 | 119–1786 |
| Default `kd` [Nm·s/rad] | 21.0 | 9.5 |
| `kd` accepted | 2.1–42.1 | 0.95–18.9 |

- A value outside the range refuses the whole call with `3204`. Nothing changes.
- The new gains take effect over 0.5–2 s, also during a move. They stay until `ResetGains()` or `AutoStart()`.
- A lower `kp` makes the arm follow its target less tightly and give way more when it is pushed.
- Folding and the other soft poses keep their own lower gains.
- While an app holds the joints the call is refused with `3205`. Set the gains in that app with [`JointStream::SetGains`](/software/sdk/cpp/arm#lv0-gains).
- `GetState` shows the gains set and the defaults. `rt/rbq/arm_joint` shows the gains applied right now.

### Speed {#speed}

Give each move a time, or speed limits. With limits, the robot picks the shortest time that keeps the move under all of them. `0` or a missing limit takes the default.

| | `ArmJointSpeed` (`MoveJ`, `MoveJDelta`) | `ArmTaskSpeed` (`MoveL`, `RotateL` and their `…Delta` with a time) |
|---|---|---|
| `vel` | fastest joint, default 0.52 rad/s (30°/s), max 1.57 (90°/s) | end effector, default 0.1 m/s, max 0.25 |
| `acc` | fastest joint, default 1.05 rad/s² (60°/s²), max 3.14 (180°/s²) | end effector, default 0.2 m/s², max 0.5 |
| `angVel` | — | orientation, default 0.52 rad/s, max 1.57 |
| `angAcc` | — | orientation, default 1.05 rad/s², max 3.14 |

A limit above its maximum is refused with `3204`. A time you give must keep the move under the maximums too: a shorter one is refused with `7109`, and `motion_time` in `GetState` holds the time the move needs. The examples print it: `0.5 s is too fast for this move … This move needs at least 0.53 s`.

A time the robot picks from the limits is at most 60 s. `Wait()` gives up after 15 s by default, so for a long move pass it more.
