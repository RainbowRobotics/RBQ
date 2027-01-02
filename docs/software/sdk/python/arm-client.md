---
layout: doc
outline: deep
---

# ArmClient API

`ArmClient` controls the RBA-1 arm with request/response calls. The [Arm Control example](/software/sdk/python/arm) uses it in steps `02`–`05`.

## Calls {#calls}

To try a call without writing code, run the test tool `python3 arm_cli.py [target]` — the same commands as the C++ [`arm_cli`](/software/sdk/cpp/arm-client).

```python
from rbq_sdk_py.core.channel import ChannelFactoryInitialize
from rbq_sdk_py.arm.arm_client import ArmClient
from rbq_sdk_py.arm.arm_api import ARM_POSE_READY, ARM_AXIS_Z

ChannelFactoryInitialize(0, "lo")   # the simulator; arm_helper.init_channel("robot") finds the device for 192.168.0.10
arm = ArmClient()
arm.SetTimeout(2.0)
arm.Init()                     # as with SportClient, before the first call
arm.AutoStart()
arm.Wait(30)                   # until every arm axis is up (up to ~25 s)
arm.MoveJ(ARM_POSE_READY)
arm.Wait()                     # until the arm has arrived
arm.ControlStart()
arm.Wait()
arm.MoveLDelta(ARM_AXIS_Z, 0.02)
arm.Wait()
code, state = arm.GetState()   # state: dict of strings
```

The methods, arguments, [speed limits](/software/sdk/cpp/arm-client#speed) and reply codes are listed in [`ArmClient`](/software/sdk/cpp/arm-client). Angles are in radians (`math.radians(30)` for 30°), as in `SportClient`. In Python `GetState()` returns `(code, dict)`, and the moves take the time or the limits as keyword arguments:

| Call | Python |
|------|--------|
| Six joints to / by angles [rad] | `MoveJ([q0, …, q5], seconds=4)`, `MoveJDelta([dq0, …, dq5], vel=0.35, acc=0.7)` (20°/s, 40°/s²) |
| One joint to / by an angle | `MoveJ(2.094, seconds=2, joint=1)` (120°), `MoveJDelta(-0.26, vel=0.35, joint=4)` (−15°) |
| Position, or position and orientation | `MoveL(0.80, 0, 0.20, seconds=3)`, `MoveL(0.80, 0, 0.20, rpy=(0, 0.52, 0), vel=0.05)` (pitch 30°) |
| Orientation | `RotateL(0, 0.52, 0, seconds=2)`, `RotateL(0, 0.52, 0, ang_vel=0.17)` (10°/s) |
| By this much from where it is | `MoveLDelta(-0.05, 0, 0, seconds=2)`, `MoveLDelta(0, 0, 0.02, rpy=(0, 0.17, 0))`, `RotateLDelta(0, 0, 0.26, seconds=2)` |
| Arm emergency stop | `EmergencyStop()`, `ClearEmergencyStop()` |
| [Gains](/software/sdk/cpp/arm-client#gains) | `SetGains([kp0, …, kp5], [kd0, …, kd5])`, `ResetGains()` |

`seconds=0` (the default) means the robot picks the time from the limits; a limit of `0` takes its default.
