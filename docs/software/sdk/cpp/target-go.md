---
layout: doc
outline: deep
---

# Target Go — C++ Example

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_target_go.cpp`

A one-shot publisher that commands the robot to **walk to a target pose** (x, y, heading) with a chosen gait and approach mode. It publishes a single `TargetGo` message on `rt/rbq/cmd/target_go` and exits.

## How it works

1. Reads `interface` and optional `x y theta gait mode` from the command line.
2. Initializes the DDS `ChannelFactory` on the given interface and creates a `Publisher<TargetGo_>` on `rt/rbq/cmd/target_go`.
3. Waits ~500 ms for DDS discovery, fills the `TargetGo` fields, publishes **once**, prints what it sent, and exits.

The on-robot **QuadWalk** locomotion engine subscribes to `rt/rbq/cmd/target_go` and executes the walk.

## Prerequisites

- RBQ SDK built and installed — see [C++ SDK Overview](/software/sdk/cpp/overview).
- The robot stack running (simulator or hardware) and reachable on the same DDS interface.
- **The robot must be powered on / in control and standing first.** If you publish a target before control is started, QuadWalk rejects it with `Can't Receive cmd: CON_START first`.

## Build

From `rbq_sdk/cpp/example/`:

```bash
bash scripts/setup.bash
bash scripts/build.bash
```

Binary: `bin-x86_64/rbq_target_go`

## Run {#run}

```bash
./bin-x86_64/rbq_target_go [interface] [x] [y] [theta] [gait] [mode]

# Simulator, everything default (interface lo, 1 m forward with wave gait):
./bin-x86_64/rbq_target_go

# Explicit arguments — the interface always comes first:
./bin-x86_64/rbq_target_go lo   1.0 0.0 0.0 0 0   # simulator
./bin-x86_64/rbq_target_go eth0 1.0 0.0 0.0 0 0   # real robot
```

All arguments are positional, so **passing coordinates requires the interface as
the first argument** — `./bin-x86_64/rbq_target_go 1.0` would be read as *interface `1.0`*,
not as *x = 1.0*.

Use the **same interface as the running robot/sim**. The default `lo` matches the
simulator and the on-robot stack; pass your NIC when the robot is on another host.

Arguments (from the example's own usage):

| Arg | Meaning | Default |
|-----|---------|---------|
| `interface` | CycloneDDS interface (`lo` sim / NIC real) | `lo` |
| `x` | target X (m), relative to start | 1.0 |
| `y` | target Y (m), relative to start | 0.0 |
| `theta` | target heading (rad) | 0.0 |
| `gait` | `0`=wave / `1`=stairs / `2`=RL | 0 |
| `mode` | `0`=rot→straight→rot / `1`=rot→diag / `2`=diag→rot / `3`=rot+diag | 0 |

## Example output

```
[rbq_target_go] published: gait=0 mode=0 x=1 y=0 theta=0
```

The program publishes once and exits; the robot then walks to the target. Verified against the MuJoCo simulator — QuadWalk receives the command on `rt/rbq/cmd/target_go`; with the robot not yet in control it logs `Can't Receive cmd: CON_START first`, so start control (power on + stand) before sending a target.
