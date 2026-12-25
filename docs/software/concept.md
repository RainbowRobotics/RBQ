---
layout: doc
outline: deep
---

# Software Overview

What you can build on the RBQ, and the ways your programs reach the robot. To set up a PC first, follow
[Developer Setup](/guides/level-0/developers-guide).

## System diagram {#system-diagram}

<figure>
  <img src='/images/software/concept-diagram.svg' alt='RBQ system diagram: your programs and the RBQ app talk to the robot PC over Wi-Fi or LAN' />
</figure>

- **All of the robot's software runs on the robot PC.** It drives the motors and sensors and answers every
  program that talks to the robot.
- **Your programs reach the robot over Wi-Fi or LAN** — from your own PC or from the optional
  [User-PC module](/manual/related-products/user-pc-module) mounted on the robot.
- **Several programs can watch the robot at once, but only one drives it.** The RBQ app, the SDK and the
  web UI share the same robot, so decide which one is in control.

## SDK levels {#sdk-levels}

The RBQ SDK gives you two ways to control the robot. Pick the one that fits what you are building.

| Level | You send | The robot does | Good for | Start here |
|:---|:---|:---|:---|:---|
| **High level (LV1)** | Gait, speed and posture commands | Walking, balance and safety | Applications, system integration, quick prototypes | [Sport Client (C++)](/software/sdk/cpp/sport-client) · [High Level Command (Python)](/software/sdk/python/high-level) · [Command topics (ROS 2)](/software/sdk/ros/topics/commands) |
| **Low level (LV0)** | Position, velocity and torque references for each joint | Only what you command — you are responsible for balance | Your own controllers, RL policies, locomotion research | [Low Level (C++)](/software/sdk/cpp/low-level) · [Low Level (Python)](/software/sdk/python/low-level) |

::: warning
At low level the robot follows your references directly. Test in the [simulator](/software/simulator/mujoco#run)
first, and keep the robot sitting or supported when you try a new controller on hardware.
:::

## Ways to connect {#interfaces}

| Interface | For | Details |
|:---|:---|:---|
| **ROS2 SDK** | ROS 2 nodes — standard `ros2 topic` / `ros2 service`, RViz2 | [ROS2 SDK](/software/sdk/ros/overview) |
| **C/C++ · Python SDK** | Your own programs over DDS, no ROS 2 needed | [C/C++ SDK](/software/sdk/cpp/overview) · [Python SDK](/software/sdk/python/overview) |
| **REST API (HTTPS)** | Scripts and the robot's web UI | [Web UI · REST API](/software/web-api) |
| **RBQ app** | Operating the robot by hand | [RBQ App](/manual/gui/introduction) |

The C++, Python and ROS 2 SDKs reach the robot the same three ways:

| Way | What | C++ · Python | ROS 2 |
|:---|:---|:---|:---|
| **Topics** | Commands and status that stream — joints, walking, sensors, cameras | Publish and subscribe ([Topics](/software/sdk/ros/topics)) | The same topics |
| **Named settings and actions** | Everything else by name — robot information, trip counters, sound, recording, obstacle avoidance, video, cameras, PTZ | `ParamClient` ([C++](/software/sdk/cpp/param-client) · [Python](/software/sdk/python/param-client)) | [Services](/software/sdk/ros/services) `/rbq/<group>/set_param` · `get_param` · `set_service` |
| **Unitree-style clients** | Walking and the arm the way Unitree's SDK does them — its programs port with a few changes | `SportClient` · `ArmClient` | [`SportClient` · `ArmClient`](/software/sdk/ros/clients) |

The REST API also has what only people do: file downloads and uploads, updates, restarts, network settings, calibration.
