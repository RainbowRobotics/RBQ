---
layout: doc
outline: deep
---

# Gazebo

## Introduction

**Open-source Ignition Gazebo (Fortress) simulator for the RBQ quadruped robot.**

Gazebo runs the **full RBQ software stack**, so **SLAM research, autonomous navigation tests and every test you would run on the real robot** can be done in simulation. In addition, it bridges sensor data onto **ROS 2**, so external nodes (for example SLAM) can subscribe to the simulated IMU, LiDAR, TF, and joint states.

| Gazebo |
|:-:|
| <img src="/images/software/gazebo.png" alt="Gazebo" width="600"> |

## Layout

| Path | Description |
|------|-------------|
| `src/` | Simulator sources → `bin/rbq_gazebo` |
| `resources/` | Worlds, robot/sensor URDFs, meshes |
| `ros2/src/sensor_bridge/` | colcon package: bridge launch, RViz config, DDS xml |
| `scripts/` | Build / run (`gazebo.bash`) / Docker scripts |

## Run with the RBQ stack {#run}

<p class="sub-title">Install</p>

```bash
# Clone
git clone https://github.com/RainbowRobotics/RBQ.git
cd RBQ

# Install dependencies (first time only)
cd rbq_simulator/rbq_gazebo && bash scripts/debian-dep.bash

# Build rbq_gazebo
bash scripts/build.bash
cd ../../
```

<hr class="sub-divider">

<p class="sub-title">Local</p>

`scripts/sim.bash --no-sim` starts the RBQ core SW without its own simulator and opens the web UI (`http://127.0.0.1:8080`, `rb` / `rainbow2026`) once it is up; `--no-gui` skips the browser. Then start the simulator:

**Quadruped**

```bash
bash scripts/sim.bash --vision --no-sim
cd rbq_simulator/rbq_gazebo
bash scripts/gazebo.bash
```

**Wheeled RBQ**

```bash
bash scripts/sim.bash --vision --no-sim -r wheel
cd rbq_simulator/rbq_gazebo
bash scripts/gazebo.bash --wheel
```

**In one command** — `--core` does both steps: the simulator script also starts the RBQ core SW (`scripts/sim.bash --no-sim`) with the robot variant, LiDAR and `-i` you give the simulator. `--vision` and `--no-gui` work as above. The core SW runs in its own terminal tabs and keeps running after the simulator stops; close those tabs to stop it.

```bash
cd rbq_simulator/rbq_gazebo
bash scripts/gazebo.bash --core --vision
bash scripts/gazebo.bash --core --vision --wheel
```

<hr class="sub-divider">

<p class="sub-title">Docker</p>

The simulator runs in Docker and joins the RBQ stack on the host:

```bash
bash scripts/sim.bash --vision --no-sim
cd rbq_simulator/rbq_gazebo
bash scripts/docker/run.bash            # quadruped
bash scripts/docker/run.bash --wheel    # wheeled RBQ
```

`run.bash` handles `--headless`, `--build` and `--no-check`, and forwards every other argument to the simulator — so `--wheel`,
`--livox` / `--ouster` and `--world <name>` pass straight through.

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE — DDS networking</p>
<p>The simulator shares <strong>DDS domain 0</strong> on the loopback interface (<code>lo</code>) with the host RBQ stack. In Docker this is provided by <code>--network host</code>. Run only one simulator at a time: MuJoCo, Gazebo and Isaac Sim use the same topics.</p>
</div>
</div>

## Options

| Option | Meaning |
|--------|---------|
| `--wheel` | Wheeled RBQ (12 leg joints + 4 driven wheels). Default is the quadruped |
| `--livox` | Livox Mid-360 x2 (front / rear). See [LiDAR](#lidar) |
| `--ouster` | Ouster OS1 x1 (rear deck). See [LiDAR](#lidar) |
| `--world <name>` | World to load. Default `empty`. See [Worlds](#worlds) |
| `--headless` | Run without the Gazebo window |
| `-i`, `--interface <name>` | DDS network interface. Default `lo` |
| `--rviz` | `gazebo.bash` only: also open RViz. See [ROS 2](#ros2) |
| `--no-ros` | `gazebo.bash` only: Gazebo alone, without the ROS 2 bridge and RViz |
| `--core` | `gazebo.bash` only: also start the RBQ core SW and open the web UI. With `--vision` it starts the Vision stack too; `--no-gui` skips the browser |

| Variant | Robot | Model |
|---------|-------|-------|
| *(none)* | RBQ quadruped — 12 joints | `resources/models/rbq10/` |
| `--wheel` | Wheeled RBQ — 12 joints + 4 driven wheels | `resources/models/rbq10_wheel/` |

`gazebo.bash` passes the matching `variant:=` to the sensor bridge, so RViz loads the same URDF.

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE — pass the variant to the RBQ stack too</p>
<p>Wheel state and references ride <code>SimInfo_.whl_joint</code> / <code>MotionRef_.whl_joint</code>, so the robot-side Motion must run with the same variant — start the stack with <code>bash scripts/sim.bash -r wheel</code> from the repository root.</p>
</div>
</div>

<hr class="sub-divider">

<p class="sub-title" id="worlds">Worlds</p>

| World | `--world` | Notes |
|-------|-----------|-------|
| RBQ test world | `empty` (default) | Stairs, obstacles, 20° / 30° slopes, slippery terrain, docking station |

Worlds are SDF files in `resources/worlds/`; `--world <name>` loads `resources/worlds/<name>.sdf`. On the first run Gazebo may download Fuel models.

| RBQ test world (default) |
|:-:|
| <img src="/images/software/gazebo-rbq-test.png" alt="RBQ test world" width="600"> |

## Sensors {#sensors}

<p class="sub-title" id="cameras">Cameras</p>

The robot's six cameras are always in the model and publish on the same topics as MuJoCo, so the Vision stack (HAL) reads them unchanged:

| Sensor | Camera | Streams |
|--------|--------|---------|
| `sensor_0`–`sensor_3` | Bottom (front, mid-front, mid-rear, rear) | depth, IR |
| `sensor_4` | Front | depth, RGB |
| `sensor_5` | Rear | depth, RGB |

Each camera is 640 x 360 at 15 fps. Topics are `rt/rbq/vision/sensor_N/<stream>/compressed`, with `camera_info` and `tf` beside them.

<hr class="sub-divider">

<p class="sub-title" id="lidar">LiDAR</p>

LiDAR is **opt-in** — nothing is spawned without a flag.

| Flag | LiDAR | Scan |
|------|-------|------|
| *(none)* | none | — |
| `--livox` | Livox Mid-360 x2, `lidar_front` (+35° up) / `lidar_rear` (−35° up) | gpu_lidar |
| `--ouster` | Ouster OS1 x1 on the rear deck, `lidar_ouster` | 32 ch × 1024 |

`gazebo.bash` forwards the same value to the sensor bridge as `lidar:=`, so one flag lines up all three:

- **Gazebo** — the spawn URDF gets that LiDAR's `<visual>` (housing) + `<sensor>` (gpu_lidar) spliced in
- **TF** — static `base_link → lidar_front | lidar_rear | lidar_ouster`
- **RViz** — loads the URDF generated for the same combination (`rbq10_livox.urdf`, …), housings included

To feed it to SLAM, give the RBQ stack the same LiDAR: `bash scripts/sim.bash --slam --no-sim -p livox`, and do not use `--no-ros` — the cloud comes over the bridge. Gazebo has no per-LiDAR IMU or per-point time, so the frames SLAM reads are not deskewed.

<hr class="sub-divider">

<p class="sub-title" id="imu">IMU</p>

The body IMU goes to Motion with the robot state every control cycle, and the bridge also publishes it as `/rbq/imu/IMU_state` (500 Hz).
There is no per-LiDAR IMU; the Vision stack (HAL) uses the body IMU (`rt/rbq/imu`) for the LiDAR frames.

## ROS 2 {#ros2}

The `sensor_bridge` publishes on **ROS 2 domain 0** over loopback (`lo`). Run your node from `rbq_simulator/rbq_gazebo` with these environment variables (CycloneDDS is required to match the bridge):

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file://$(pwd)/ros2/src/sensor_bridge/config/cyclonedds_gazebo.xml
```

QoS is the `ros_gz_bridge` default, Reliable · KeepLast 10 for every topic (override per-topic in `ros2/src/sensor_bridge/config/bridge.yaml`):

<div class="ros-topics">

| ROS 2 Topic | Type | Note |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Sim time |
| `/rbq/imu/IMU_state` | `sensor_msgs/msg/Imu` | Body IMU |
| `/rbq/lidar/lidar_front/points` | `sensor_msgs/msg/PointCloud2` | LiDAR cloud |
| `/rbq/lidar/lidar_rear/points` | `sensor_msgs/msg/PointCloud2` | LiDAR cloud |
| `/rbq/lidar/lidar_ouster/points` | `sensor_msgs/msg/PointCloud2` | LiDAR cloud |
| `/tf` | `tf2_msgs/msg/TFMessage` | Transforms |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint states |

</div>

`/tf` carries two independent chains. `world → robot` is the Gazebo **ground truth** pose,
published by the `rbq_gazebo` bridge. `local_world → base_link` is the **state estimator**
output (IMU + leg odometry, origin at boot/reset), published by RBQ SW. Ground truth is
deliberately attached to `robot` rather than `base_link` so the two never compete for the
same parent frame.

`/rbq/odometry`, `/rbq/imu` and `/rbq/joint_states` come from the RBQ stack over DDS, not the bridge.
Under `--sim` they use the simulation clock, so `use_sim_time` nodes see one time base.

`--rviz` opens RViz with the bundled sensor view (`ros2/src/sensor_bridge/rviz/rbq_sensors.rviz`):

```bash
bash scripts/gazebo.bash --rviz
bash scripts/gazebo.bash --livox --rviz
```

<div class="sb sb-warning">
<div class="sb-icon"><span class="sb-warn" aria-hidden="true">⚠</span></div>
<div class="sb-content">
<p class="custom-block-title">WARNING — RViz is empty without the RBQ stack</p>
<p>RViz's Fixed Frame <code>local_world</code> comes from the RBQ stack, not from Gazebo. Start <code>bash scripts/sim.bash --vision --no-sim</code> alongside it, or set the Fixed Frame to <code>world</code>.</p>
</div>
</div>

## See also

- [MuJoCo](/software/simulator/mujoco) — MuJoCo simulator
- [Isaac Sim](/software/simulator/isaac-sim) — Isaac Sim simulator
- [Isaac Gym](/software/simulator/rbq-gym) / [Isaac Lab](/software/simulator/rbq-lab) — RL training environments
- [Simulator overview](/software/simulator/overview)
