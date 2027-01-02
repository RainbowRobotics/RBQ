---
layout: doc
outline: deep
---

# Isaac Sim

## Introduction

**Isaac Sim simulator for the RBQ quadruped robot.**

Isaac Sim runs the **full RBQ software stack**, so **SLAM research, autonomous navigation tests and every test you would run on the real robot** can be done in simulation. It joins the running RBQ stack as a DDS peer on the same topics, so the robot software runs unchanged. It uses the same robot model as the [Isaac Lab](/software/simulator/rbq-lab) training environment, and adds USD worlds with stairs, ramps and rough terrain.

| Isaac Sim |
|:-:|
| <img src="/images/software/isaac-sim.png" alt="Isaac Sim" width="600"> |

## Layout

| Path | Description |
|------|-------------|
| `rbq_simulator/rbq_sim/rbq_sim/` | Simulator sources (Python) |
| `rbq_simulator/rbq_sim/worlds/` | USD worlds that ship with the package |
| `rbq_simulator/rbq_sim/scripts/` | Run / environment scripts |
| `resources/urdf/` | Robot models — `rbq10.urdf` (quadruped) / `rbq10_wheel.urdf` (wheeled) |
| `scripts/install/isaacsim.bash` | Installs Isaac Sim |

## Run with the RBQ stack {#run}

<p class="sub-title">Install</p>

- Ubuntu 22.04 and an NVIDIA RTX GPU. NVIDIA's own list is [Isaac Sim 5.1 requirements](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html).
- Isaac Sim 5.1.0 and Isaac Lab, installed by the script below into the same conda environment (`rbq-lab`) as Isaac Lab. The environment takes about 22 GB of disk.

| | Tested PC | Recommended |
|---|---|---|
| CPU | Intel Core Ultra 7 265KF (20 cores) | Recent 8-core or more. Physics runs on one CPU core, so single-core speed sets the real-time factor |
| GPU | GeForce RTX 5080, 16 GB | GeForce RTX 5080 or higher, 16 GB |
| RAM | 64 GB | 32 GB or more |
| Disk | NVMe SSD | 50 GB free on an SSD |
| Driver | NVIDIA 580.159 | NVIDIA 580 branch |

On the tested PC, with the RBQ stack running, the simulator ran at about 0.85x real time headless and about 0.6x with the window open, using about 6 GB of RAM and 1.5 GB of GPU memory.

```bash
# Clone
git clone https://github.com/RainbowRobotics/RBQ.git
cd RBQ

# Install Isaac Sim (first time only, as a normal user; only the apt step asks for sudo)
bash scripts/install/isaacsim.bash
```

<hr class="sub-divider">

<p class="sub-title">Local</p>

`scripts/sim.bash --no-sim` starts the RBQ core SW without its own simulator and opens the web UI (`http://127.0.0.1:8080`, `rb` / `rainbow2026`) once it is up; `--no-gui` skips the browser. Then start the simulator:

**Quadruped**

```bash
bash scripts/sim.bash --vision --no-sim
cd rbq_simulator/rbq_sim
bash scripts/sim.bash --vision
```

**Wheeled RBQ**

```bash
bash scripts/sim.bash --vision --no-sim -r wheel
cd rbq_simulator/rbq_sim
bash scripts/sim.bash --vision --wheel
```

**In one command** — `--core` does both steps: the simulator script also starts the RBQ core SW (`scripts/sim.bash --no-sim`) with the robot variant, LiDAR and `-i` you give the simulator. `--vision` and `--no-gui` work as above. The core SW runs in its own terminal tabs and keeps running after the simulator stops; close those tabs to stop it.

```bash
cd rbq_simulator/rbq_sim
bash scripts/sim.bash --core --vision
bash scripts/sim.bash --core --vision --wheel
```

The first start takes a few minutes while Isaac Sim builds its shader cache.

<hr class="sub-divider">

<p class="sub-title">Docker</p>

There is no Docker image for Isaac Sim yet. Install it on the host as above.

<hr class="sub-divider">

<p class="sub-title">Control period</p>

Isaac Sim runs slower than real time: about 0.85x headless and about 0.6x with the window open. The simulator keeps Motion in step with simulation time, so the robot software still sees a 2 ms control period:

- Physics runs at 1 kHz. Every 2 ms of simulation time the simulator sends its state and waits for Motion's reply before it moves on.
- Motion therefore runs exactly one control cycle per 2 ms of simulation time, however slow the rendering is. The robot moves slower on screen, not differently.
- Every 5 seconds the console prints a line such as `lockstep ON acked 1472/1472 timeouts 0`. `timeouts 0` means no control cycle was skipped.
- Without Motion the simulator holds the sitting pose and runs at real-time pace.

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE — DDS networking</p>
<p>The simulator shares <strong>DDS domain 0</strong> on the loopback interface (<code>lo</code>) with the RBQ stack. Most hosts have no multicast on <code>lo</code>, so <code>rbq_sim/scripts/sim.bash</code> loads <code>rbq_simulator/rbq_sim/cyclonedds_sim.xml</code>. Run only one simulator at a time: MuJoCo, Gazebo and Isaac Sim use the same topics.</p>
</div>
</div>

## Options

| Option | Meaning |
|--------|---------|
| `--wheel` | Wheeled RBQ (12 leg joints + 4 driven wheels). Default is the quadruped |
| `--world <name>` | World to load. Default `rbq_test`. See [Worlds](#worlds) |
| `--headless` | Run without the Isaac Sim window |
| `-i`, `--interface <name>` | DDS network interface. Default `lo` |
| `--vision` | Simulate the robot's cameras. See [Cameras](#cameras) |
| `--livox` | Livox Mid-360 x2 (front / rear). See [LiDAR](#lidar) |
| `--ouster` | Ouster OS1 x1 (rear deck). See [LiDAR](#lidar) |
| `--rviz` | Also open RViz. See [ROS 2](#ros2) |
| `--core` | `rbq_sim/scripts/sim.bash` only: also start the RBQ core SW and open the web UI. With `--vision` it starts the Vision stack too; `--no-gui` skips the browser |

| Variant | Robot | Model |
|---------|-------|-------|
| *(none)* | RBQ quadruped — 12 joints | `resources/urdf/rbq10.urdf` |
| `--wheel` | Wheeled RBQ — 12 joints + 4 driven wheels | `resources/urdf/rbq10_wheel.urdf` |

`rbq_sim/scripts/sim.bash` passes the matching `variant:=` to the sensor bridge, so RViz loads the same URDF.

<div class="sb sb-note">
<div class="sb-icon"><span class="sb-note-i" aria-hidden="true">i</span></div>
<div class="sb-content">
<p class="custom-block-title">NOTE — pass the variant to the RBQ stack too</p>
<p>Wheel state and references ride <code>SimInfo_.whl_joint</code> / <code>MotionRef_.whl_joint</code>, so the robot-side Motion must run with the same variant — start the stack with <code>bash scripts/sim.bash -r wheel</code> from the repository root.</p>
</div>
</div>

<hr class="sub-divider">

<p class="sub-title" id="worlds">Worlds</p>

| Kind | `--world` | Notes |
|------|-----------|-------|
| RBQ test world | `rbq_test` (default) | The same RBQ test world as MuJoCo / Gazebo. Works offline |
| Flat ground | `empty` | No download |
| Isaac Sim samples | `grid`, `office`, `hospital`, `simple_room`, `warehouse`, `depot`, `warehouse_shelves`, `warehouse_forklifts` | Downloaded from NVIDIA on first use |
| Bundled | `stairs_course`, `two_floor_office`, `terrain_park` | Work offline |

| Bundled world | Contents |
|---------------|----------|
| `rbq_test` | The same layout as MuJoCo: pyramid stairs (0.15 m x 6), 20° / 30° slopes, obstacle bars (0.10 / 0.15 / 0.20 m), slippery strips, the docking station with its ArUco markers, grating stairs, a ball and bricks |
| `stairs_course` | 32 x 16 m hall with stairs (0.10 m and 0.15 m rise), 10° / 15° / 20° ramps, rough blocks, stepping stones and curbs |
| `two_floor_office` | Two floors joined by a switchback staircase (0.15 m x 20 steps), with room loops on both floors |
| `terrain_park` | 40 x 40 m outdoor park with pyramid stairs, rough terrain, a 15° hill and a raised plaza with stairs and a ramp |

| RBQ test world (default) |
|:-:|
| <img src="/images/software/isaac-sim-rbq-test.png" alt="RBQ test world" width="600"> |

<p class="sub-title">Using your own USD</p>

Add an entry to `WORLDS` in `rbq_simulator/rbq_sim/rbq_sim/worlds.py`, then run it by name:

```python
"my_site": {"spawn": (0.0, 0.0, 0.30, 0.0),   # x, y, z [m], yaw [rad]
            "usd": "/path/to/my_site.usd"},    # absolute path, or a file:// / omniverse:// URL
```

```bash
bash rbq_simulator/rbq_sim/scripts/sim.bash --core --world my_site
```

The USD replaces the flat ground, so it must contain a floor with collision. The robot starts sitting at the spawn pose. If the floor is not at height 0, raise `z` by the floor height.

## Sensors {#sensors}

<p class="sub-title" id="cameras">Cameras</p>

`--vision` adds the robot's six cameras at the same poses as in MuJoCo and publishes them on the same topics, so the Vision stack (HAL) reads them as it does from MuJoCo:

| Sensor | Camera | Streams |
|--------|--------|---------|
| `sensor_0`–`sensor_3` | Bottom (front, mid-front, mid-rear, rear) | depth, IR |
| `sensor_4` | Front | depth, RGB |
| `sensor_5` | Rear | depth, RGB |

Each camera is 640 x 360 at 15 fps of simulation time. Topics are `rt/rbq/vision/sensor_N/<stream>/compressed` (RGB and IR as JPEG, depth as 16-bit PNG in mm), with `camera_info` and `tf` beside them. Rendering six cameras is heavy: on the tested PC the headless simulator dropped from about 0.85x to about 0.36x real time, so the cameras deliver about 5 frames per wall-clock second.

<hr class="sub-divider">

<p class="sub-title" id="lidar">LiDAR</p>

`--livox` and `--ouster` put the same LiDARs on the same topics as [MuJoCo](/software/simulator/mujoco) and [Gazebo](/software/simulator/gazebo), so the Vision stack (HAL) and SLAM read them unchanged. Add the same flag to the RBQ core SW (`--core` passes it on as `-p livox` / `-p ouster`).

| Flag | LiDAR | Scan |
|------|-------|------|
| `--livox` | Livox Mid-360 pair, `lidar_front` / `lidar_rear` | MuJoCo's non-repetitive Mid-360 pattern, 24000 points per frame, 50 m |
| `--ouster` | Ouster OS1 on the rear deck, `lidar_ouster` | 1024 x 32 over ±22.5°, 0.1–100 m |

Each LiDAR scans at 10 Hz of simulation time and publishes `rt/rbq/lidar/<name>` (PointCloud2 in the sensor frame), `<name>/imu` (200 Hz) and `<name>/tf`. All rays of a frame are cast at one instant, so `time` is 0 on every point and there is no motion distortion to correct (deskew). Rays are cast against the world as it is at start; the robot itself and objects that move later are not seen.

<hr class="sub-divider">

<p class="sub-title" id="imu">IMU</p>

The body IMU goes to Motion with the robot state every control cycle, and the RBQ stack publishes it as `rt/rbq/imu`.
With `--livox` or `--ouster` each LiDAR also has its own IMU (`rt/rbq/lidar/<name>/imu`, 200 Hz).

## ROS 2 {#ros2}

The simulator and the RBQ stack publish on **ROS 2 domain 0** over loopback (`lo`), so ROS 2 nodes see them as ordinary topics — no bridge is needed. Run your node with these environment variables (CycloneDDS is required; the XML is the one `rbq_sim/scripts/sim.bash` uses, since most hosts have no multicast on `lo`):

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file://$(pwd)/rbq_simulator/rbq_sim/cyclonedds_sim.xml   # from the repository root
```

Every topic is Reliable. History is KeepLast 8 for the RBQ stack topics (`/rbq/imu`, `/rbq/joint_states`, `/rbq/odometry`, `local_world → base_link` on `/tf`) and KeepLast 1 for the simulator topics.

<div class="ros-topics">

| ROS 2 Topic | Type | Note |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Sim time |
| `/rbq/imu` | `sensor_msgs/msg/Imu` | Body IMU |
| `/rbq/joint_states` | `sensor_msgs/msg/JointState` | Joint states |
| `/rbq/odometry` | `nav_msgs/msg/Odometry` | Odometry |
| `/tf` | `tf2_msgs/msg/TFMessage` | Transforms |
| `/rbq/lidar/<name>` | `sensor_msgs/msg/PointCloud2` | LiDAR cloud |
| `/rbq/lidar/<name>/imu` | `sensor_msgs/msg/Imu` | LiDAR IMU |
| `/rbq/vision/sensor_N/<stream>/compressed` | `sensor_msgs/msg/CompressedImage` | Camera image |

</div>

`/tf` has no ground-truth chain: `local_world → base_link` is the **state estimator** output (IMU + leg odometry, origin at boot/reset), published by RBQ SW.
Isaac Sim runs slower than real time, so the RBQ stack stamps its topics with the simulator's `/clock` — run your nodes with `use_sim_time:=true`.
The 500 Hz topics are written only while a reader is subscribed.

`--rviz` opens RViz with the bundled sensor view (robot model, TF, cameras, LiDAR) from [Gazebo](/software/simulator/gazebo#ros2)'s package. Build it once — it needs ROS 2 Humble but not Gazebo:

```bash
source /opt/ros/humble/setup.bash && (cd rbq_simulator/rbq_gazebo/ros2 && colcon build --symlink-install)

bash rbq_simulator/rbq_sim/scripts/sim.bash --core --rviz
bash rbq_simulator/rbq_sim/scripts/sim.bash --core --rviz --livox
```

Joint states and the Fixed Frame `local_world` come from the RBQ stack, so use `--rviz` with `--core` or a running core SW.

## See also

- [MuJoCo](/software/simulator/mujoco) — MuJoCo simulator
- [Gazebo](/software/simulator/gazebo) — Ignition Gazebo simulator
- [Isaac Gym](/software/simulator/rbq-gym) / [Isaac Lab](/software/simulator/rbq-lab) — RL training environments
- [Simulator overview](/software/simulator/overview)
