---
layout: doc
outline: deep
---

# MuJoCo

## Introduction

**Open-source MuJoCo simulator for the RBQ quadruped robot.**

MuJoCo runs the **full RBQ software stack**, so **SLAM research, autonomous navigation tests and every test you would run on the real robot** can be done in simulation. It joins the running RBQ stack as a DDS peer, so the same RBQ software that runs on the real robot runs unchanged against the simulator.

| MuJoCo |
|:-:|
| <img src="/images/software/mujoco.png" alt="MuJoCo" width="600"> |

## Layout

| Path | Description |
|------|-------------|
| `src/` | Simulator sources → `bin/rbq_mujoco` |
| `resources/model/` | MJCF models — `default.xml` (quadruped) / `wheel.xml` (wheeled), each including the robot and `env/environment.xml` |
| `scripts/` | Build / run (`mujoco.bash`) / Docker scripts |

## Run with the RBQ stack {#run}

<p class="sub-title">Install</p>

```bash
# Clone
git clone https://github.com/RainbowRobotics/RBQ.git
cd RBQ

# Install dependencies (first time only)
cd rbq_simulator/rbq_mujoco && bash scripts/debian-dep.bash

# Build rbq_mujoco
bash scripts/build.bash
cd ../../
```

`scripts/sim.bash` runs the RBQ stack in Docker, so Docker is the only thing to install for it —
the script offers to install Docker when it is missing. The first run builds the `rbq-sim` image,
which takes a few minutes. Logs go to `log/sim-docker/`, and Ctrl-C stops the stack. Settings
changed from the app while it runs are not kept after it stops.

| `sim.bash` option | What it does |
|:---|:---|
| `--vision` | Also run the vision modules (camera sensors, stair climbing) |
| `--no-gui` | Do not open the robot's [web UI](/software/web-api#web-ui) in the browser. Without it, the script opens `http://127.0.0.1:8080` once the robot is up |
| `--help` | Show every option |

<hr class="sub-divider">

<p class="sub-title">Local</p>

`scripts/sim.bash --no-sim` starts the RBQ core SW without its own simulator and opens the web UI (`http://127.0.0.1:8080`, `rb` / `rainbow2026`) once it is up; `--no-gui` skips the browser. Then start the simulator:

**Quadruped**

```bash
bash scripts/sim.bash --vision --no-sim
cd rbq_simulator/rbq_mujoco
./bin/rbq_mujoco
```

**Wheeled RBQ**

```bash
bash scripts/sim.bash --vision --no-sim -r wheel
cd rbq_simulator/rbq_mujoco
./bin/rbq_mujoco --wheel
```

**In one command** — `--core` does both steps: the simulator script also starts the RBQ core SW (`scripts/sim.bash --no-sim`) with the robot variant, LiDAR and `-i` you give the simulator. `--vision` and `--no-gui` work as above. The core SW runs in its own terminal tabs and keeps running after the simulator stops; close those tabs to stop it.

```bash
cd rbq_simulator/rbq_mujoco
bash scripts/mujoco.bash --core --vision
bash scripts/mujoco.bash --core --vision --wheel
```

<hr class="sub-divider">

<p class="sub-title">Docker</p>

The simulator runs in Docker and joins the RBQ stack on the host:

```bash
bash scripts/sim.bash --vision --no-sim
cd rbq_simulator/rbq_mujoco
bash scripts/docker/run.bash            # quadruped
bash scripts/docker/run.bash --wheel    # wheeled RBQ
```

`run.bash` supplies the model path itself. It handles `--headless`, `--build`, `--test [seconds]`,
`--gpu` and `--no-check`, and forwards every other argument to the simulator — so `--wheel`,
`--livox` and `--ouster` pass straight through. The image carries no ROS, so `--rviz` works on the host only.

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
| `--ouster` | Ouster OS1 x1 (rear deck): draws the housing only. See [LiDAR](#lidar) |
| `-p`, `--path <mjcf>` | MJCF model to load. Defaults to the selected variant's model under `resources/model/` |
| `-i`, `--interface <name>` | DDS network interface. Default `lo`, which is what the on-host RBQ stack uses |
| `--selftest [seconds]` | Run headless for N seconds (default 3) and exit with the result. Used by `scripts/docker/run.bash --test` |
| `--rviz` | `mujoco.bash` only: also open RViz. See [ROS 2](#ros2) |
| `--core` | `mujoco.bash` only: also start the RBQ core SW and open the web UI. With `--vision` it starts the Vision stack too; `--no-gui` skips the browser |

The wheeled RBQ needs the same variant on the RBQ stack (`scripts/sim.bash -r wheel`): wheel state and
references ride `SimInfo_.whl_joint` / `MotionRef_.whl_joint`.

<hr class="sub-divider">

<p class="sub-title" id="worlds">Worlds</p>

| World | File | Notes |
|-------|------|-------|
| RBQ test world (default) | `resources/model/env/environment.xml` | Stairs, slopes, obstacle bars, slippery strips, docking station. Used by both `default.xml` and `wheel.xml` |

To load another world, pass your own MJCF with `-p`; the joint layout still comes from the variant flag.

| RBQ test world (default) |
|:-:|
| <img src="/images/software/mujoco-rbq-test.png" alt="RBQ test world" width="600"> |

## Sensors {#sensors}

<p class="sub-title" id="cameras">Cameras</p>

The robot's six cameras always run and publish only to topics someone reads, so the Vision stack (HAL) reads them as it does on the robot:

| Sensor | Camera | Streams |
|--------|--------|---------|
| `sensor_0`–`sensor_3` | Bottom (front, mid-front, mid-rear, rear) | depth, IR |
| `sensor_4` | Front | depth, RGB |
| `sensor_5` | Rear | depth, RGB |

Cameras match a real robot's calibration (resolution, focal length, mounting), all at 15 fps: the bottom cameras are 640 x 360, the front/rear depth 1280 x 720, and the front/rear RGB 1920 x 1080 from a separate camera at the RGB sensor's position, as on the robot. Topics are `rt/rbq/vision/sensor_N/<stream>/compressed`, with `camera_info` and `tf` beside them — encoded only while something subscribes, as on the robot. The HAL reads the uncompressed `rt/rbq/sim/vision/sensor_N/<stream>` (`sensor_msgs/Image`) instead, so the simulator does not spend CPU compressing images the HAL would decode right away.

For front RGB and depth, the HAL prefers the local vision topics `/rbq/vision/sim/front/rgb` and `/rbq/vision/sim/front/depth`. It keeps listening on DDS for each stream until the first local frame arrives.

<hr class="sub-divider">

<p class="sub-title" id="lidar">LiDAR</p>

LiDAR is **opt-in** — nothing is drawn and no LiDAR runs without a flag.

| Flag | LiDAR | Scan |
|------|-------|------|
| *(none)* | none | — |
| `--livox` | Livox Mid-360 x2, `lidar_front` (+35° up) / `lidar_rear` (−35° up) | Non-repetitive Mid-360 pattern, 24000 points per frame, 50 m |
| `--ouster` | Ouster OS1 x1 on the rear deck, `lidar_ouster` | Not simulated yet: draws the housing and adds its mass |

Each Livox scans at 10 Hz and publishes `rt/rbq/lidar/<name>` (PointCloud2 in the sensor frame), `<name>/imu` (200 Hz) and `<name>/tf`.
All rays of a frame are cast at one instant, so `time` is 0 on every point and there is no motion distortion to correct (deskew).
The flag also adds the sensor's collision hull and mass, so the robot cannot walk under an overhang that would hit the LiDAR.

To feed it to SLAM, give the RBQ stack the same LiDAR: `bash scripts/sim.bash --slam --no-sim -p livox`. The Vision stack (HAL) turns the cloud into the frames SLAM reads.

<hr class="sub-divider">

<p class="sub-title" id="imu">IMU</p>

The body IMU goes to Motion with the robot state every control cycle, and the RBQ stack publishes it as `rt/rbq/imu`.
With `--livox` each LiDAR also has its own IMU (`rt/rbq/lidar/<name>/imu`, 200 Hz).

## ROS 2 {#ros2}

The simulator and the RBQ stack publish on **ROS 2 domain 0** over loopback (`lo`), so ROS 2 nodes see them as ordinary topics — no bridge is needed. Run your node with these environment variables (CycloneDDS is required):

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file://$(pwd)/rbq_simulator/rbq_gazebo/ros2/src/sensor_bridge/config/cyclonedds_gazebo.xml   # from the repository root
```

`lo` needs multicast for discovery; `mujoco.bash` turns it on (`sudo ip link set lo multicast on`).

Every topic is Reliable · KeepLast 8.

<div class="ros-topics">

| ROS 2 Topic | Type | Note |
|---|---|---|
| `/rbq/imu` | `sensor_msgs/msg/Imu` | Body IMU |
| `/rbq/joint_states` | `sensor_msgs/msg/JointState` | Joint states |
| `/rbq/odometry` | `nav_msgs/msg/Odometry` | Odometry |
| `/tf` | `tf2_msgs/msg/TFMessage` | Transforms |
| `/rbq/lidar/lidar_front` | `sensor_msgs/msg/PointCloud2` | LiDAR cloud |
| `/rbq/lidar/lidar_rear` | `sensor_msgs/msg/PointCloud2` | LiDAR cloud |
| `/rbq/lidar/<name>/imu` | `sensor_msgs/msg/Imu` | LiDAR IMU |
| `/rbq/vision/sensor_N/<stream>/compressed` | `sensor_msgs/msg/CompressedImage` | Camera image |

</div>

`/tf` has no ground-truth chain: `local_world → base_link` is the **state estimator** output (IMU + leg odometry, origin at boot/reset), published by RBQ SW.
MuJoCo runs in real time, so every topic is stamped with the PC's system time — do not set `use_sim_time`.
The 500 Hz topics are written only while a reader is subscribed.

`--rviz` opens the same RViz view as [Gazebo](/software/simulator/gazebo#ros2). Build its package once — it needs ROS 2 Humble but not Gazebo:

```bash
source /opt/ros/humble/setup.bash && (cd rbq_simulator/rbq_gazebo/ros2 && colcon build --symlink-install)

cd rbq_simulator/rbq_mujoco
bash scripts/mujoco.bash --rviz
bash scripts/mujoco.bash --livox --rviz
```

| | MuJoCo | Gazebo |
|---|---|---|
| Time base | PC system time | simulation time (`/clock`, `use_sim_time`) |
| Joint states | `/rbq/joint_states` (RBQ stack) | `/joint_states` (Gazebo bridge) |
| Livox cloud | `/rbq/lidar/lidar_*` | `/rbq/lidar/lidar_*/points` |

Joint states and the Fixed Frame `local_world` come from the RBQ stack, so run it alongside.

## See also

- [Gazebo](/software/simulator/gazebo) — Ignition Gazebo simulator
- [Isaac Sim](/software/simulator/isaac-sim) — Isaac Sim simulator
- [Isaac Gym](/software/simulator/rbq-gym) / [Isaac Lab](/software/simulator/rbq-lab) — RL training environments
- [Simulator overview](/software/simulator/overview)
