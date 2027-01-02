---
layout: doc
outline: deep
---

# SportClient API

`SportClient` sends high-level commands (stand, walk, gait, posture) to the robot as request/response calls. The [Sport Client example](/software/sdk/python/sport-client) exposes each call as a terminal command; the table lists them with the method each one calls.

## Quick use {#quick-use}

```python
from rbq_sdk_py.sport.sport_client import SportClient

sport = SportClient()
sport.Init()

sport.BalanceStand()
sport.Move(vx=0.5, vy=0.0, vyaw=0.0)
sport.SwitchGait(ID_DEFAULT_MODE)
sport.Damp()
```

## Commands {#commands}

Type `list` at the prompt to print all commands.

| ID | Name | SportClient method called |
|----|------|--------------------------|
| 0 | `damp` | `Damp()` — emergency stop: every joint goes to high damping and the robot collapses |
| 1 | `balance_stand` | `BalanceStand()` — stand up |
| 2 | `stop_move` | `StopMove()` — stop in place |
| 3 | `stand_down` | `StandDown()` — sit down |
| 4 | `recovery_stand` | `RecoveryStand()` — stand up (same as `BalanceStand()`) |
| 5 | `move` | `Move(0.0, 0.0, 0.5)` — rotate in place |
| 6 | `switch_gait` | `SwitchGait(0)` — switch to the walk gait (`49`) |
| 7 | `speed_level` | `SpeedLevel(1)` — fast: `move` speeds × 1.5 |
| 8 | `get_state` | `GetState()` — print the robot state |
| 9 | `body_height` | `BodyHeight(-0.1)` — body 10 cm lower |
| 10 | `stand_up` | `StandUp()` — stand up (same as `BalanceStand()`) |
| 15 | `pose` | `BodyPosition(0.0, 0.0, -0.1, 0.2)` — body 10 cm lower, turned 0.2 rad |
| 16 | `euler` | `Euler(0.2, 0.3, 0.3)` — tilt the body (roll, pitch, yaw in radians) |

> Every command except `move` waits for the robot's answer and prints its code. `move` does not wait and prints
> `0`.

> `move`, `body_height`, `pose` and `euler` act only when control mode is HighLevel. The example turns it on at
> start by publishing `true` on `rt/rbq/cmd/switch_control_mode` (ROS
> [`/rbq/cmd/switch_control_mode`](/software/sdk/ros/topics/commands#rbq-cmd-switch-control-mode)); moving the gamepad stick
> turns it off again. While it is off the robot answers `3205` (rejected) instead of `0`. `Move()` does not wait for
> that answer and returns `0`; `LastMoveCode()` returns the robot's answer to the latest `Move()`. `move` also needs a
> walking gait — run `switch_gait` (6) before `move`.

> A robot that is not standing also answers `3205` to `StandUp()`, `BalanceStand()`, `RecoveryStand()` and
> `SwitchGait()` when gear the robot does not know keeps talking on the equipment bus and the payload weight is 0, or
> when an option program blocks standing. The code is the same as for control mode; the robot's system log tells them
> apart (`[StandGate] … refused`). Set the payload weight first
> ([`/rbq/ref/payload_params`](/software/sdk/ros/topics/commands#rbq-ref-payload-params)).

> `switch_gait` sets the walk gait `49`. `SwitchGait(1)` (running) sets the same gait — `49` takes its fast policy
> above 1.5 m/s on its own. `SwitchGait(2)` (climb) sets the vision walk `48`, which uses the robot's vision for the
> terrain; without vision it keeps walking without terrain input and gives no warning. 

> `Euler(roll, pitch, yaw)` takes radians. `BodyHeight(h)` and the `z` of `BodyPosition(x, y, z, yaw)` are metres
> from the default height; its `yaw` is radians. Standing (gait `1`), the robot follows roll ±25°, pitch ±20°,
> yaw ±25° and height −0.15 to +0.05 m. Walking (`48`, `49`), it follows only pitch (±25°) and height (−0.25 to
> +0.1 m). Larger values are clipped. The pose stays while you `move` or `stop_move` and goes back to level on
> `stand_up`, `stand_down`, `balance_stand`, `recovery_stand` and `damp`. If the robot sits, falls or is stopped another
> way (the app, an e-stop), the SDK drops the pose and the next `move` or `stop_move` levels the body — a robot stood up again in
> HighLevel mode before that may keep the last pose. The robot cannot shift its body forward or
> sideways, so `BodyPosition` returns `3204` (parameter error) unless `x` and `y` are `0`.

> `SpeedLevel(-1)` is slow, `0` normal (the default) and `1` fast: the robot multiplies `move` speeds by 0.5, 1 or
> 1.5. The gait's own speed limit still applies. The level goes back to `0` when the robot software restarts.

> `get_state` prints the robot's answer, one key per line:

| Key | Value |
|-----|-------|
| `fsm_id` | Current gait ID ([Gait State IDs](/software/sdk/ros/reference#gait-state-ids)) |
| `fsm_name` | Current gait name |
| `speed_level` | `-1`, `0` or `1` |
| `control_mode` | `1` HighLevel, `0` joystick |
| `is_standing` | `1` or `0` |
| `is_fall` | `1` or `0` |

> A program written with Unitree's own A2 Python SDK (`unitree_sdk2_python`) runs on the robot unchanged: the robot
> answers Unitree's `SportClient` with the same codes and publishes Unitree's state topic `rt/lf/sportmodestate`
> (`SportModeState_`, 50 Hz). Turn control mode to HighLevel first, as above — Unitree's SDK has no such step. Unitree's
> `GetState` gets Unitree's state names in `fsm_id` and `fsm_name` — `PASSIVE` (control off or fallen), `STAND_DOWN`
> (sitting), `STAND_UP` (standing), `DEFAULT_MODE` (walking), `RUNNING_MODE`, `CLIMB_MODE` (vision walk), `RECOVERY` — and
> `auto_recovery_switch` and `process_state` are `0`. Values the robot does not have (obstacle ranges, path points) are `0`.
