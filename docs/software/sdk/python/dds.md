---
layout: doc
outline: deep
---

# DDS Basics

How a Python program joins the robot's DDS network, publishes commands and reads state. The topic names are those of the [ROS 2 topic reference](/software/sdk/ros/topics) with an `rt/` prefix — `/rbq/imu` is `rt/rbq/imu` here.

## Initialize DDS

```python
from rbq_sdk_py.core.channel import ChannelFactoryInitialize

# Interface name — "lo" for the simulator and the on-robot stack,
# a NIC such as "eth0" to reach a robot from another host
ChannelFactoryInitialize(0, nic)
```

Pass `None` (or omit the second argument) to let CycloneDDS auto-detect the interface.
The bundled examples default to `"lo"` instead of auto-detecting, so they match the
simulator without any argument.

## Publishing custom messages

```python
from rbq_sdk_py.core.channel import ChannelPublisher
# IDL types are imported from the example's _rbq_idl package
from _rbq_idl import HighLevelCommand_, Bool_

pub = ChannelPublisher("rt/rbq/cmd/high_level", HighLevelCommand_)
pub.Init()

msg = HighLevelCommand_()
msg.gait_state = 1
msg.vel_x = 0.5
pub.Write(msg)
```

## Subscribing to messages

```python
from rbq_sdk_py.core.channel import ChannelSubscriber
from rbq_sdk_py.idl.sensor_msgs.msg.dds_ import Imu_

def on_imu(sample):
    print(sample.angular_velocity.x)

sub = ChannelSubscriber("rt/rbq/imu", Imu_)
sub.Init(handler=on_imu, queueLen=4)
```

## Joystick (Linux `/dev/input/js*`)

The Python examples include a self-contained `Joy` class that reads raw Linux joystick events without any external dependency:

```python
joy = Joy("/dev/input/js0")
joy.open()

while True:
    joy.poll()
    lx = deadzone(joy.ax[AXIS_LX], DEADZONE)
    ly = deadzone(joy.ax[AXIS_LY], DEADZONE)
    joy.end_frame()
    time.sleep(0.01)
```

The `pick_joy_path(argv)` helper auto-detects a connected gamepad (prefers Logitech/Xbox/Wireless by name, then falls back to the first `/dev/input/js*` node).
