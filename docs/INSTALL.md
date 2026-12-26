# Installation

Two machines run this codebase: a **laptop/desktop** (simulation, development) and the **Jetson** on the rover. Both use Ubuntu 24.04 + ROS 2 Jazzy. Build with `tools/build.sh` (laptop) or `tools/build.sh jetson` (rover, skips Gazebo).

- [Laptop / simulation](#laptop--simulation)
- [Jetson / real rover](#jetson--real-rover)

## Laptop / simulation

### 1. What you need before you start

| | |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Jalisco |
| Simulator | Gazebo **Harmonic** (`gz-sim8`) |
| RAM | 8 GB minimum, 16 GB comfortable |
| CPU | 4 physical cores minimum — the simulation is CPU-bound |
| GPU | Any OpenGL-capable GPU. The simulated LiDAR and camera are rendered sensors |

This guide assumes you have **just finished installing ROS 2 Jazzy** and have done
nothing else. Every other dependency is covered below.

If you have not sourced ROS 2 in this shell yet:

```bash
source /opt/ros/jazzy/setup.bash
```

Add it to your `~/.bashrc` so you do not have to think about it again:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

---

### 2. Install the dependencies

Most of this is done for you. The `package.xml` files declare **60 dependency keys**
that `rosdep` resolves and installs automatically — all of Nav2, the Gazebo bridge,
`ros2_control`, `grid_map`, `twist_mux`, `robot_localization`, RViz, `xacro`, NumPy,
SciPy, Eigen, spdlog and yaml-cpp. `libpcl-dev` and the OpenCV runtime arrive
transitively through `pcl_conversions` and `cv_bridge`.

So there are only three steps: bootstrap tools, `rosdep`, and a short list of genuine
gaps.

#### 2.1 Bootstrap tools

These have to exist before `rosdep` can run.

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git wget \
  python3-colcon-common-extensions \
  python3-rosdep python3-vcstool
```

Initialise `rosdep` once per machine (skip the `init` line if it says it is already
initialised):

```bash
sudo rosdep init
rosdep update
```

#### 2.2 Let rosdep do the work

Run this **after** cloning the workspace (section 4) — it reads the `package.xml` files:

```bash
cd ~/rover_ws
rosdep install --from-paths src --ignore-src -r -y --skip-keys livox_ros_driver2
```

`--skip-keys livox_ros_driver2` is required. That package is a source build in a
separate workspace (section 3) and has no apt package, so `rosdep` cannot resolve it
and will stop on it otherwise.

#### 2.3 The gaps rosdep cannot cover

These are needed but not declared in any `package.xml`, so `rosdep` will not install
them. This is the complete list.

```bash
# Build-time: SC-PGO's CMakeLists does find_package() on these without
# declaring them. Without them the build fails at the SC-PGO stage.
sudo apt install -y libceres-dev libgtsam-dev libopencv-dev

# Runtime: used by launch files rather than linked against, so nothing declares them.
sudo apt install -y \
  ros-jazzy-apriltag-ros ros-jazzy-apriltag-msgs \
  ros-jazzy-grid-map-visualization \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-teleop-twist-joy ros-jazzy-joy
```

| package | why rosdep misses it |
|---|---|
| `libceres-dev`, `libgtsam-dev` | SC-PGO's `CMakeLists.txt` requires Ceres and GTSAM; its `package.xml` declares neither. `libceres-dev` pulls `libgoogle-glog-dev` and `libeigen3-dev` with it |
| `libopencv-dev` | SC-PGO does `find_package(OpenCV REQUIRED)` and needs **headers**. `cv_bridge` only pulls the OpenCV *runtime* libraries |
| `apriltag_ros`, `apriltag_msgs` | Used by `apriltag.launch.py` and our AprilTag nodes; declared by nothing |
| `grid_map_visualization` | Launched by FastDEM's `run.launch.py`; declared by nothing |
| `teleop_twist_keyboard`, `teleop_twist_joy`, `joy` | Only ever launched, never linked |
| `livox_ros_driver2` | Not an apt package at all — see section 3 |

#### 2.4 Optional Python extras

```bash
sudo apt install -y python3-pil python3-tk     # only if you need the two below
pip3 install python-can --break-system-packages
```

| package | needed for |
|---|---|
| `pillow` (`PIL`) | regenerating the arenas and AprilTag textures |

`numpy`, `scipy` and `yaml` are already handled by `rosdep`.

> **The first build needs an internet connection.** FastDEM looks for `nanoGrid` and,
> not finding it, downloads it from GitHub with CMake's `FetchContent`. Later builds
> work offline.

> **Note:** OpenCV is not required by the *perception* nodes. `cube_detector.py` and
> `apriltag_overlay.py` deliberately use NumPy only, so they run without `cv2`. The
> `libopencv-dev` above is purely to compile SC-PGO.

---

### 3. Build the Livox driver (separate workspace — do this first)

**This is the step people miss, and without it this workspace will not build.**
`FAST_LIO` depends on `livox_ros_driver2` for the `CustomMsg` LiDAR message type. That
driver lives in **its own workspace**, built with its own script, and **must be sourced
before you build or run this workspace**.

#### 3.1 Livox-SDK2 (a prerequisite of the driver)

```bash
cd ~
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
mkdir build && cd build
cmake .. && make -j$(nproc)
sudo make install
sudo ldconfig
```

Verify:

```bash
ls /usr/local/lib/liblivox_lidar_sdk_shared.so
```

#### 3.2 The ROS 2 driver

Give `git clone` the full destination path — it creates the directories for you, so
there is no `mkdir` step:

```bash
cd ~
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ws_livox/src/livox_ros_driver2
```

`build.sh` lives inside the cloned repo. Run it from there:

```bash
cd ~/ws_livox/src/livox_ros_driver2
./build.sh jazzy
```

`build.sh` builds the whole `ws_livox` workspace itself — do **not** run `colcon build`
here.

#### 3.3 Source it before anything else

```bash
source ~/ws_livox/install/setup.bash
```

**Order matters.** Source `ws_livox` *before* this workspace, in every terminal, or
`FAST_LIO` will not find `livox_ros_driver2`. The convenient version:

```bash
echo "source ~/ws_livox/install/setup.bash" >> ~/.bashrc
```

---

### 4. Build this workspace

```bash
git clone https://github.com/InterplanetarCodebase/ARCh_rover_sim_ws.git ~/rover_ws
cd ~/rover_ws
```

Now run the `rosdep` step from [section 2.2](#22-let-rosdep-do-the-work) — it needs the
sources present:

```bash
cd ~/rover_ws
rosdep install --from-paths src --ignore-src -r -y --skip-keys livox_ros_driver2
```

Then build with the script, which sources ROS **and** the Livox workspace for you
(their order is recorded in `install/setup.bash`, so always build through it):

```bash
cd ~/rover_ws
tools/build.sh            # everything, including the Gazebo simulation
source install/setup.bash
```

`--symlink-install` matters: Python nodes are symlinked rather than copied, so editing a
script takes effect without rebuilding. Two consequences worth knowing:

- a new Python script **must be executable** (`chmod +x`) before it will run
- deleting a source file leaves a dangling symlink in `install/`

If the build runs out of memory, limit parallelism (extra arguments go to colcon):

```bash
tools/build.sh full --parallel-workers 2
```

#### Every new terminal

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash
source ~/rover_ws/install/setup.bash
```

---

## Jetson / real rover

### 2. Set up the Jetson

> ROS 2 **Jazzy** binaries need **Ubuntu 24.04**. On a JetPack release based on
> Ubuntu 22.04, run Jazzy in a container.

#### 2.1 ROS 2 Jazzy and tools

Install ROS 2 Jazzy (`ros-jazzy-desktop` or `ros-jazzy-ros-base`) following the official
instructions, then:

```bash
sudo apt update
sudo apt install -y build-essential cmake git wget can-utils \
  python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo rosdep init        # skip if it says it is already initialised
rosdep update
```

#### 2.2 Livox Mid-360 driver (its own workspace — build this first)

FAST-LIO uses `livox_ros_driver2`'s message types, so this must exist before this
workspace will build.

```bash
cd ~
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir build && cd build
cmake .. && make -j$(nproc) && sudo make install && sudo ldconfig

cd ~
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ws_livox/src/livox_ros_driver2
cd ~/ws_livox/src/livox_ros_driver2
./build.sh jazzy        # builds the whole ws_livox itself; do not run colcon here
```

Network: the Mid-360 talks UDP over Ethernet. Give the Jetson's Ethernet port a static
address on the lidar's subnet (e.g. `192.168.1.50/24`) and put that host IP and the
lidar's IP into `~/ws_livox/src/livox_ros_driver2/config/MID360_config.json`
(`host_net_info` and `lidar_configs[0].ip`). Keep `xfer_format = 1` (Livox
CustomMsg) in `msg_MID360_launch.py`: FAST-LIO uses each point's exact timestamp from
it; the PointCloud2 format would make FAST-LIO estimate them instead.

#### 2.3 ZED 2i (only for AprilTags and cube detection)

Install the ZED SDK for your JetPack and build
[`zed-ros2-wrapper`](https://github.com/stereolabs/zed-ros2-wrapper) in its own
workspace. The nodes here expect `camera_name:=zed2i`, i.e. topics under
`/zed2i/zed_node/…`.

#### 2.4 Clone and build this workspace

```bash
git clone https://github.com/InterplanetarCodebase/ARCh_rover_sim_ws.git ~/rover_ws
cd ~/rover_ws

source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash

rosdep install --from-paths src --ignore-src -r -y --skip-keys livox_ros_driver2

# Needed but not declared by any package.xml, so rosdep will not install them:
sudo apt install -y libceres-dev libgtsam-dev libopencv-dev \
  ros-jazzy-apriltag-ros ros-jazzy-apriltag-msgs ros-jazzy-grid-map-visualization \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-teleop-twist-joy ros-jazzy-joy

tools/build.sh jetson --parallel-workers 2   # no Gazebo; 2 workers keep peak memory down
```

The first build needs internet: FastDEM downloads `nanoGrid` with CMake `FetchContent`.

Add to `~/.bashrc` (order matters — Livox before this workspace):

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_livox/install/setup.bash
source ~/rover_ws/install/setup.bash
```

#### 2.5 CAN bus

```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
candump can0                    # replies from the drivers should scroll
```

`real_bringup.launch.py` raises the link itself (`bring_up_can:=true`, the default),
which needs `CAP_NET_ADMIN`. Grant it to `ip` once rather than running ROS as root:

```bash
sudo setcap cap_net_admin+ep $(which ip)
```

A UART/serial CAN adapter must be presented as a kernel CAN device first:
`sudo slcand -o -s8 /dev/ttyTHS0 can0 && sudo ip link set can0 up`.

#### 2.6 Viewing from a laptop (optional)

Run RViz on a laptop on the same network instead of on the Jetson. Both machines need
the same `ROS_DOMAIN_ID` (and this workspace built, for the RViz configs and meshes):

```bash
export ROS_DOMAIN_ID=7          # same number on both machines
ros2 run rviz2 rviz2 -d ~/rover_ws/src/rover_bringup/rviz/terrain_verification.rviz
```

**CycloneDDS: use `<AllowMulticast>spdp</AllowMulticast>`, not `true`.** With `true`, DDS
*data* also goes out as multicast on the Wi-Fi card, so a laptop RViz that cannot keep up
with `/cloud_registered` backs up even local traffic: measured `/livox/imu` arriving at
94 Hz and 6 s late, and FAST-LIO drifting 18 m in 45 s standing still. With `spdp`
(multicast for discovery only) local data stays on loopback: 200 Hz, 1 ms. FAST-LIO also
publishes from worker threads (`FAST_LIO/src/async_publisher.hpp`), so a slow subscriber
can no longer stall the estimator. In RViz set the point-cloud displays to
**Best Effort, depth 1**.

---
