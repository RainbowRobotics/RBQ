---
layout: doc
outline: deep
---

# DDS Basics

How a C++ program joins the robot's DDS network, publishes commands and reads state. The topic names are those of the [ROS 2 topic reference](/software/sdk/ros/topics) with an `rt/` prefix — `/rbq/imu` is `rt/rbq/imu` here.

## Initialize DDS in your application

Every application must call `ChannelFactory::Instance().Init()` once before creating any publisher or subscriber:

```cpp
#include <rbq_sdk/dds/ChannelFactory.hpp>

// Interface name — "lo" for the simulator and the on-robot stack,
// a NIC such as "eth0" to reach a robot from another host.
// Init() itself defaults to "lo" when no interface is given.
rbq_sdk::ChannelFactory::Instance().Init(0, argv[1]);
```

## Publishing messages

```cpp
#include <rbq_sdk/dds/Publisher.hpp>
#include <rbq_sdk/idl/rbq/HighLevelCommand_.hpp>

rbq_sdk::Publisher<rbq_msgs::msg::dds_::HighLevelCommand_> pub("rt/rbq/cmd/high_level");

rbq_msgs::msg::dds_::HighLevelCommand_ msg;
msg.gait_state()      = 1;    // STANDING
msg.gait_transition() = true;
msg.vel_x()           = 0.5f;
pub.write(msg);
```

## Subscribing to messages

```cpp
#include <rbq_sdk/dds/Subscriber.hpp>
#include <rbq_sdk/idl/ros2/Imu_.hpp>

sensor_msgs::msg::dds_::Imu_ imuMsg;
rbq_sdk::Subscriber<sensor_msgs::msg::dds_::Imu_> sub(&imuMsg, "rt/rbq/imu");

// imuMsg is updated each time a new sample arrives.
```

## Key DDS topics

| Direction | Topic | Message type | Description |
|-----------|-------|--------------|-------------|
| Publish   | `rt/rbq/cmd/high_level` | `HighLevelCommand_` | Gait + velocity command |
| Publish   | `rt/rbq/cmd/switch_control_mode` | `Bool_` | Enable/disable EXT_JOY mode |
| Publish   | `rt/rbq/ref/motion/_20` | `MotionRef_` | Per-joint position/gain reference |
| Publish   | `rt/rbq/cmd/motion/owner/_20` | `JointOwnershipCmd_` | Claim joint ownership |
| Subscribe | `rt/rbq/imu` | `Imu_` | IMU angular velocity + orientation |
| Subscribe | `rt/rbq/leg_joint` | `LegJointInfo_` | Leg joint position and velocity |
| Subscribe | `rt/rbq/ref/motion/_0` | `MotionRef_` | Final blended reference (read-back) |
| Subscribe | `rt/rbq/joy` | `Joy_` | Joystick axes forwarded by the stack |
| Subscribe | `rt/rbq/system_log` | `SystemLog_` | Robot-side system log stream — `log_level` + `log_msg`, ~10 Hz |
