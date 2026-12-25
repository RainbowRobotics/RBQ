---
layout: doc
outline: deep
---

# External CAN port — C++ Example

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_can_port.cpp`

Sends one CAN frame on the robot's **external CAN port** and prints the frames your device sends. It reads the `CanState` the robot reports on `rt/rbq/can/state`, publishes one `CanFrame` (id `0x123`, four bytes) on `rt/rbq/can/tx`, prints every `CanFrame` from `rt/rbq/can/rx` for 10 seconds and exits.

## How it works

1. Reads `interface` from the command line.
2. Initializes the DDS `ChannelFactory` on the given interface, creates a `Publisher<CanFrame_>` on `rt/rbq/can/tx`, a `Subscriber<CanState_>` on `rt/rbq/can/state` and a `Subscriber<CanFrame_>` on `rt/rbq/can/rx`. The two frame endpoints use history depth 64, because frames come in bursts.
3. Waits 1 s for DDS discovery and the 10 Hz state. If no state arrived, or the state says the port is off, it prints why and exits.
4. Prints the bitrate the port runs at and publishes the frame **once**.
5. Prints each received frame for 10 s and exits.

The port is turned on and its bitrate set in the operator app, or from your program with `ParamClient` and the `ext_can.*` names ([Motion services](/software/sdk/ros/services/motion#external-can-port)). On the robot, **Network** passes the frame to Motion, which writes it to the bus; frames read from the bus come back the same way on `rt/rbq/can/rx`. The robot does not filter by id.

## Prerequisites

- RBQ SDK built and installed — see [C++ SDK Overview](/software/sdk/cpp/overview).
- The robot stack running and reachable on the same DDS interface.
- **A CAN FD robot**, with the port turned on — in the operator app (`Settings` › `External CAN port`) or with `ext_can.enabled`. Set the same bitrate as your device. While the port is off the example prints `the port is off` and exits. The simulator has no CAN device, so the port cannot be turned on there.
- A CAN device on the external CAN port. With nothing connected the frame is not acknowledged and nothing is received.

## Build

From `rbq_sdk/cpp/example/`:

```bash
bash scripts/setup.bash
bash scripts/build.bash
```

Binary: `bin-x86_64/rbq_can_port`

## Run {#run}

```bash
./bin-x86_64/rbq_can_port <interface>

# From another host on the robot network:
./bin-x86_64/rbq_can_port eth0

# On the robot PC:
./bin-x86_64/rbq_can_port lo
```

**The interface is required.** Use the interface that reaches the robot — `lo` when running on the robot PC, your NIC from another host.

| Arg | Meaning | Default |
|-----|---------|---------|
| `interface` | CycloneDDS interface (`lo` on the robot / NIC from another host) | — |

## Example output

```
[rbq_can_port] port open at 500000 bps
[rbq_can_port] sent 123 [4] 01 02 03 04 - printing received frames for 10 s
rx 181 [8] 10 27 00 00 3C 00 00 00
rx 181 [8] 10 27 01 00 3C 00 00 00
rx x18DAF110 [3] 02 10 03
```

Values depend on the device. Each line is the id in hex, the number of data bytes in brackets and the bytes; an `x` before the id marks a 29-bit id. If the port is off the example prints `the port is off - turn it on in the operator app (Settings > External CAN port)`, and without the robot stack `no state on rt/rbq/can/state (Network not running?)`.

## Turn the port on from your program {#config}

`rbq_can_port_config` does what `Settings` › `External CAN port` does in the app, with the [`ext_can.*` names](/software/sdk/ros/services/motion#external-can-port) of `/rbq/motion/set_param`. It is built with the other examples (`bin-x86_64/rbq_can_port_config`).

```bash
./bin-x86_64/rbq_can_port_config eth0                          # show the port
./bin-x86_64/rbq_can_port_config eth0 classic 500000           # open as 500 kbps classic CAN
./bin-x86_64/rbq_can_port_config eth0 fd 1000000 4000000       # open as CAN FD, 1 Mbps / 4 Mbps data
./bin-x86_64/rbq_can_port_config eth0 off                      # give can2 back to the arm
```

```
applied
port on, frames flowing, classic CAN 500000 bps, last change result 0 (0 ok, 1 invalid value, 2 arm attached, 3 link failed)
```

The core of it — every `ext_can.*` name in one call, so the robot applies them together:

```cpp
rbq_sdk::ParamClient motion("motion");
motion.SetTimeout(std::chrono::seconds(10));   // the answer comes after can2 has relinked
const auto r = motion.SetParam({{"ext_can.enabled", true}, {"ext_can.fd", false}, {"ext_can.bitrate", 500000}});
// r.front().ok, r.front().reason
```

It prints `failed - not owner` while a device holds control in the operator app — release control there first — and `failed - the arm is attached on can2` on a robot with an arm.
