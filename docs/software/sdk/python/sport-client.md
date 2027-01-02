---
layout: doc
outline: deep
---

# Sport Client — Python Example

**Source**: `rbq_sdk/python/example/sport/rbq_sport_client.py`

Python port of the C++ [`rbq_sport_client`](/software/sdk/cpp/sport-client).  
An interactive terminal application that sends **SportClient** commands to the robot one at a time — one request per line you enter.

## How it works

The program has a single main loop that:
1. Reads a line of input from `stdin` (`list`, a command name, or a command ID).
2. Updates the active `TestOption`.
3. Calls the matching `SportClient` method once, then waits for the next line.

## Prerequisites

- `rbq_sdk_py` installed — see [Python SDK Overview](/software/sdk/python/overview).
- Robot stack running (simulation or hardware) and reachable on the chosen network interface.

## Run

From `rbq_sdk/python/example/sport/`:

```bash
python3 rbq_sport_client.py [networkInterface]

# Simulator / on-robot stack — interface defaults to lo
python3 rbq_sport_client.py

# Real robot — pass the interface that reaches it
python3 rbq_sport_client.py eth0
```

## Available commands

The commands and what each `SportClient` call does are listed in [SportClient API](/software/sdk/python/sport-client-api).

## Usage example

```
$ python3 rbq_sport_client.py eth0
Input "list " to list all test option ...
balance_stand
Test: balance_stand, test_id: 1
Request successed: balance_stand, code: 0
move
Test: move, test_id: 5
Request successed: move, code: 0
```

## Key implementation notes

- **`SetTimeout(25.0)`**: The Python `SportClient` sets a 25-second timeout — relevant for RPC-style calls like `GetState`.
- **One request per line**: `input()` blocks until you press Enter, so the loop sends one request per line — it does not repeat the command.
- **`get_state`**: Prints every key of the robot's answer.

## Differences from the C++ version

| Aspect | C++ | Python |
|--------|-----|--------|
| Timeout | default | `SetTimeout(25.0)` set explicitly |
| `ConvertToInt` on failure | returns `-1` | returns `None` (no false match on ID 0) |
| Terminal input | `std::getline` blocking | `input()` blocking |
| Error message | prints count | prints count |

## See also

- [Sport Client Joystick (Python)](/software/sdk/python/sport-client-joy)
- [Sport Client (C++)](/software/sdk/cpp/sport-client)
- [Python SDK Overview](/software/sdk/python/overview)
