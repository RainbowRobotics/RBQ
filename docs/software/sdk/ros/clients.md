---
layout: doc
outline: deep
---

# SportClient · ArmClient

The ROS 2 SDK has the same `SportClient` and `ArmClient` as the C++ SDK — the same header names, methods and reply codes, on ROS 2 (package `rbq_client`). A program written for the C++ SDK's clients builds as a ROS 2 node with one change: start with `rclcpp::init` instead of `ChannelFactory::Init`.

## Use in your package {#use}

```xml
<!-- package.xml -->
<depend>rclcpp</depend>
<depend>rbq_client</depend>
```

```cmake
# CMakeLists.txt
find_package(rclcpp REQUIRED)
find_package(rbq_client REQUIRED)
add_executable(my_node src/my_node.cpp)
target_compile_features(my_node PRIVATE cxx_std_17)
ament_target_dependencies(my_node rclcpp rbq_client)
```

```cpp
#include <iostream>
#include <map>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rbq_sdk/dds/SportClient.hpp>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rbq_sdk::SportClient sport;
    if (sport.StandUp() != rbq_sdk::RPC_OK) return 1;

    std::map<std::string, std::string> state;
    sport.GetState(state);
    std::cout << state["fsm_name"] << std::endl;

    sport.StandDown();
    rclcpp::shutdown();
}
```

- Each client opens its own node and spins it on its own thread, so a call gets its answer whether or not your program spins its nodes.
- Which robot it talks to follows `ROS_DOMAIN_ID` and `CYCLONEDDS_URI`, as for every node — see [Network & DDS](/software/sdk/ros/network).
- Do not build the same program against the C++ SDK too: both define `rbq_sdk::Client`.

## Methods and reply codes {#methods}

They are the C++ SDK's, word for word: [SportClient API](/software/sdk/cpp/sport-client-api) · [ArmClient API](/software/sdk/cpp/arm-client). `SetTimeout`, `SetNoReply` and the `RPC_*` codes work the same.

## Examples {#examples}

```bash
source rbq_sdk/ros2/install/setup.bash
ros2 run rbq_examples rbq_sport_client    # the menu of the C++ Sport Client example
ros2 run rbq_examples rbq_arm_cli         # every ArmClient call, as the C++ arm_cli
```

Type `list` for the commands. `rbq_sport_client` turns external control mode on at start, as the [C++ example](/software/sdk/cpp/sport-client) does.

## What goes over the network {#wire}

| Client | Request | Reply | Type |
|:---|:---|:---|:---|
| `SportClient` | `/api/sport/request` | `/api/sport/response` | `api/msg/Request` · `api/msg/Response` |
| `ArmClient` | `/api/arm/request` | `/api/arm/response` | `api/msg/Request` · `api/msg/Response` |

The same channel and message as the C++ and Python SDKs — the robot cannot tell them apart.
