---
layout: doc
outline: deep
---

# Sport Client — C++ Example

**Source**: `rbq_sdk/cpp/example/src/rbq/rbq_sport_client.cpp`

An interactive terminal application that sends **SportClient** commands to the robot one at a time.  
Type a command name (or its numeric ID) and press Enter; the application sends that command once.

## How it works

The program has a single loop that:
1. Reads a line of input from `stdin` (`list`, a command name, or a command ID).
2. Updates the current `test_option`.
3. Calls the matching `SportClient` method once, then waits for the next line.

There is **no separate control thread** — the terminal read blocks until the user presses Enter, making this a simple sequential test harness.

## Prerequisites

- RBQ SDK built and installed — see [C++ SDK Overview](/software/sdk/cpp/overview).
- Robot stack running (simulation or hardware) and reachable on the same network.

## Build

From `rbq_sdk/cpp/example/`:

```bash
bash scripts/setup.bash
bash scripts/build.bash
```

Binary: `bin-x86_64/rbq_sport_client`

## Run

```bash
./bin-x86_64/rbq_sport_client [networkInterface]

# Simulator / on-robot stack — interface defaults to lo
./bin-x86_64/rbq_sport_client

# Real robot — pass the interface that reaches it
./bin-x86_64/rbq_sport_client eth0
```

## Available commands

The commands and what each `SportClient` call does are listed in [SportClient API](/software/sdk/cpp/sport-client-api).

## Usage example

```
$ ./bin-x86_64/rbq_sport_client eth0
Input "list " to list all test option ...
balance_stand
Test: balance_stand, test_id: 1
Request successed: balance_stand, code: 0
move
Test: move, test_id: 5
Request successed: move, code: 0
```

## Key implementation notes

- **SetNoReply(true)**: The `SportClient` is initialized with `SetNoReply(true)`. This fires each request as a DDS publish without waiting for an RPC response — suitable for high-frequency control over WiFi where round-trip latency is unpredictable.
- **One request per line**: `std::getline` blocks until you press Enter, so the loop sends one request per line — it does not repeat the command.
- **Error counting**: A `res_count` variable accumulates consecutive failures and prints the count alongside error codes.

## See also

- [Sport Client (Joystick)](/software/sdk/cpp/sport-client-joy)
- [High Level Command](/software/sdk/cpp/high-level)
- [C++ SDK Overview](/software/sdk/cpp/overview)
