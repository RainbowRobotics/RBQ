---
layout: doc
outline: deep
---

# Gait & Status Values

Complete reference for the gait IDs and the `rbq_msgs/RobotStatus` fields used across ROS 2 topics and SDK calls.

## Gait State IDs {#gait-state-ids}

Set via `/rbq/cmd/switch_gait` (Sub) or the `gait_state` field of `rbq_msgs/HighLevelCommand`; the current
value is reported on `/rbq/robot_status` → `gait_id` (Pub). Commands and status share **one** gait enum —
every id below means the same thing whether you send it on `HighLevelCommand.gait_state` or read it back
from `robot_status.gait_id`.

### Standard gaits

Sent on `HighLevelCommand.gait_state` / `switch_gait`, and reported back unchanged on `robot_status.gait_id`.

| ID | Constant | Description |
|:---:|:---|:---|
| `-3` | — | Fall Recovery — automatic recovery attempt after a fall |
| `-2` | `STATE_FALL` | Fall Mode — triggered upon unexpected loss of balance |
| `-1` | `STATE_OFF` | Control Off — all actuators disabled |
| `0` | `STATE_SIT` | Sitting — low posture, resting on the ground |
| `1` | `STATE_STAND` | Standing — neutral posture, ready to walk |
| `2` | `STATE_AIM` | Aim Mode — aiming posture for targeting |
| `3` | `STATE_WALK` | Walk Mode — walking trot gait |
| `4` | `STATE_STAIRS` | Stairs Mode — stair-adaptive gait using the camera sensor |
| `5` | `STATE_WAVE` | Wave Mode — walking wave gait |
| `6` | `STATE_RUN` | Run Mode — high-speed trot. Refused while the robot carries too heavy a payload |
| `10` | — | Docking — auto-docking sequence |

> `-3` and `10` have no `STATE_*` constant in `HighLevelCommand.msg`. `-3`, `-2` and `-1` are status only —
> `switch_gait` and `HighLevelCommand` ignore them. `10` starts docking (wave, blind) on `switch_gait` only —
> `HighLevelCommand` ignores it. [`/rbq/cmd/dock`](/software/sdk/ros/topics/commands#rbq-cmd-dock) lets you pick the walk and vision mode.

### RL-based gaits

RL gaits use learned locomotion policies that run in the walking controller.

| ID | Constant | Description |
|:---:|:---|:---|
| `48` | `STATE_RL_WALK_VISION` | RL Walk (Vision) — learned walking gait with vision-based terrain adaptation |
| `49` | `STATE_RL_WALK` | RL Walk — learned walking gait |

::: tip Setting an RL gait
Only `48` and `49` are supported. The other `STATE_RL_*` constants in `HighLevelCommand.msg` (`30`–`47`) are deprecated internal gaits — they remain only for source compatibility and will be removed in a future release.
`48` uses the robot's vision for the terrain; without vision it keeps walking without terrain input and gives no warning.
On a slope, `48` and `49` lower the forward speed limit: it starts to drop once the body pitch passes 5° and is 1.0 m/s from 15° up, uphill and downhill alike. A larger forward speed is clipped without an error.
:::

<figure style="margin-top: 1.5rem; text-align: center;">
  <img src='/images/software/gait-diagram.svg' alt='Gait state transition diagram' style="display: block; margin: 0 auto; width: 100%; max-width: 1180px;" />
</figure>

## Robot Status Fields {#robot-status-fields}

Every field of `/rbq/robot_status`, including the docking-state values, is on [Status Topics](/software/sdk/ros/topics/status#rbq-robot-status).

## Typical initialization sequence {#init-sequence}

Monitor these flags after sending `/rbq/cmd/auto_start`:

```
can_check  → true   (CAN verified)
find_home  → true   (encoders homed)
con_start  → true   (control running)
gait_id    → 0      (STATE_SIT, ready for commands)
```

Once all three flags are `true`, the robot accepts gait and motion commands.
