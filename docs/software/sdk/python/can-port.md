---
layout: doc
outline: deep
---

# External CAN port — Python Example

**Source**: `rbq_sdk/python/example/sport/rbq_can_port.py`

Python port of the C++ [External CAN port](/software/sdk/cpp/can-port). Sends one `CanFrame_` (id `0x123`, four bytes) on `rt/rbq/can/tx` to the robot's **external CAN port**, then prints the `CanFrame_` messages from `rt/rbq/can/rx` for 10 seconds.

## How it works

1. Reads `interface` from the command line.
2. Calls `ChannelFactoryInitialize(0, interface)`, then creates `ChannelPublisher("rt/rbq/can/tx", CanFrame_)`, a `ChannelSubscriber("rt/rbq/can/state", CanState_)` with a handler that keeps the latest state, and a `ChannelSubscriber("rt/rbq/can/rx", CanFrame_)` with `queueLen=64`, because frames come in bursts.
3. Waits 1 s for DDS discovery and the 10 Hz state. If no state arrived, or the state says the port is off, it prints why and exits.
4. Prints the bitrate the port runs at and publishes the frame **once**.
5. Prints each received frame for 10 s and exits.

The port is turned on and its bitrate set in the operator app, or from your program with `ParamClient` and the `ext_can.*` names ([Motion services](/software/sdk/ros/services/motion#external-can-port)). The robot passes frames to and from the bus as they are and does not filter by id.

## Prerequisites

- `rbq_sdk_py` importable — see [Python SDK Overview](/software/sdk/python/overview).
- The robot stack running on the same DDS interface.
- **A CAN FD robot**, with the port turned on — in the operator app (`Settings` › `External CAN port`) or with `ext_can.enabled`. Set the same bitrate as your device. While the port is off the example prints `the port is off` and exits. The simulator has no CAN device, so the port cannot be turned on there.
- A CAN device on the external CAN port. With nothing connected the frame is not acknowledged and nothing is received.

## Run

```bash
cd RBQ/rbq_sdk/python/example/sport
python3 rbq_can_port.py <networkInterface>

# From another host on the robot network:
python3 rbq_can_port.py eth0

# On the robot PC:
python3 rbq_can_port.py lo
```

**The interface is required.**

The argument is identical to the [C++ version](/software/sdk/cpp/can-port#run). Use the interface that reaches the robot — `lo` when running on the robot PC, your NIC from another host.

## Example output

```
[rbq_can_port] port open at 500000 bps
[rbq_can_port] sent 123 [4] 01 02 03 04 - printing received frames for 10 s
rx 181 [8] 10 27 00 00 3C 00 00 00
rx 181 [8] 10 27 01 00 3C 00 00 00
rx x18DAF110 [3] 02 10 03
```

Values depend on the device. Each line is the id in hex, the number of data bytes in brackets and the bytes; an `x` before the id marks a 29-bit id.

## Turn the port on from your program {#config}

`rbq_can_port_config.py` does what `Settings` › `External CAN port` does in the app, with the [`ext_can.*` names](/software/sdk/ros/services/motion#external-can-port) of `/rbq/motion/set_param`. The arguments and output are the same as the [C++ version](/software/sdk/cpp/can-port#config).

```bash
python3 rbq_can_port_config.py eth0                          # show the port
python3 rbq_can_port_config.py eth0 classic 500000           # open as 500 kbps classic CAN
python3 rbq_can_port_config.py eth0 fd 1000000 4000000       # open as CAN FD, 1 Mbps / 4 Mbps data
python3 rbq_can_port_config.py eth0 off                      # give can2 back to the arm
```

The core of it — every `ext_can.*` name in one call, so the robot applies them together:

```python
motion = ParamClient("motion", timeout=10.0)  # the answer comes after can2 has relinked
motion.Init()
r = motion.SetParam({"ext_can.enabled": True, "ext_can.fd": False, "ext_can.bitrate": 500000})[0]
# r.ok, r.reason
```

It prints `failed - not owner` while a device holds control in the operator app — release control there first — and `failed - the arm is attached on can2` on a robot with an arm.
