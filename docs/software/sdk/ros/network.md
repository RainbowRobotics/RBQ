---
layout: doc
outline: deep
---

# Network & DDS Configuration

The robot's software uses **CycloneDDS** and speaks ROS 2-compatible DDS directly. This page shows how to set
up your PC so it finds the robot's topics and services.

## Network {#network-topology}

| Host | Role | Default IP |
|:---|:---|:---|
| Wi-Fi access point | Connects the robot and your PC | `192.168.0.1` |
| Robot PC | Runs all of the robot's software; publishes every topic and serves every service | `192.168.0.10` |
| User PC (U-PC) — mounted inside the robot | Runs your ROS 2 nodes (option) | `192.168.0.12` |
| User PC (U-PC) — outside the robot | Runs your ROS 2 nodes (option) | `192.168.0.13` |

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">If the U-PC does not respond</p>
<p>The U-PC uses <code>192.168.0.12</code> when it is mounted inside the robot, and <code>192.168.0.13</code> when it sits outside. If you cannot connect, attach a monitor to the U-PC and check its current IP. If it is using a different address, set it statically to the address above.</p>
</div>
</div>

Your PC must be on the same subnet as the robot (`192.168.0.0/24`) and answer `ping 192.168.0.10` before DDS can find the robot.

## Required setup {#required-setup}

### 1. Set the RMW implementation {#rmw}

The robot and every terminal on your PC must use CycloneDDS:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

Add it to `~/.bashrc` so every new terminal has it:

```bash
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
source ~/.bashrc
```

### 2. Domain ID {#domain-id}

The robot uses the **default domain 0**. Leave `ROS_DOMAIN_ID` unset on your PC (or set it to `0`).

## Verify connectivity {#verify}

```bash
# 1. Ping the robot
ping 192.168.0.10

# 2. Check that the topics appear
ros2 topic list

# 3. Echo a live topic
ros2 topic echo /rbq/imu --once
```

## Firewall {#firewall}

If ping works but `ros2 topic list` shows nothing, UFW may be blocking DDS traffic:

```bash
# Allow DDS traffic on the Wi-Fi interface (replace wlp4s0)
sudo ufw allow in on wlp4s0
sudo ufw allow out on wlp4s0

# Or turn UFW off while testing
sudo ufw disable
```

## Troubleshooting {#troubleshooting}

### No topics appear {#no-topics}

1. Check that your PC reaches the robot: `ping 192.168.0.10`
2. Check that `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` is set in **every** terminal you use.
3. If your PC has more than one network interface (Wi-Fi and Ethernet), name the one on the robot network:

```bash
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
  <NetworkInterface name="wlp4s0"/>
</Interfaces></General></Domain></CycloneDDS>'
```

Replace `wlp4s0` with your interface name (`ip link show` lists them).

### Topics appear but lag or drop {#lag}

Multicast can be unreliable on some Wi-Fi routers. Tell CycloneDDS the robot's address directly:

```bash
export CYCLONEDDS_URI='<CycloneDDS><Domain><General>
  <Interfaces><NetworkInterface name="wlp4s0"/></Interfaces>
</General><Discovery><Peers><Peer address="192.168.0.10"/></Peers></Discovery>
</Domain></CycloneDDS>'
```

### `rbq_msgs` types show as unknown {#unknown-types}

Build and source the SDK workspace on your PC:

```bash
source /opt/ros/humble/setup.bash
cd rbq_sdk/ros2
colcon build --symlink-install
source install/setup.bash
```
