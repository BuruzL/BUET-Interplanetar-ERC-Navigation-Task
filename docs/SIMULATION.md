# Simulation

Gazebo (gz sim) with the same autonomy stack as the real rover. Worlds come from the competition packages (`src/<COMPETITION>/<pkg>/worlds/worlds.yaml`), so `world:=<name>` finds any of them.

### 5. Run it

ARCh Site Preparation arena (25 × 25 m outdoor), full autonomy, default stack:

```bash
ros2 launch rover_bringup sim_bringup.launch.py
```

That is the ARCh site-prep arena, with the Activity 4 cube detector. Give it
**about 50 seconds**: the stack starts in stages on purpose. FAST-LIO waits 30 s so the
rover has settled onto the terrain before it estimates gravity from the IMU; starting it
while the rover still moves permanently tilts the odom frame.

RViz opens with `ground_navigation.rviz` (fixed frame `map`): the robot, FAST-LIO's
cloud, **green ground points / red obstacle points** from the segmentation, both
costmaps and the plans. Send a goal with RViz's **2D Goal Pose** button. The global
costmap fills in as the rover drives and **keeps** what it has seen (see §8).

> **Performance note:** the Gazebo GUI costs you **half your LiDAR rate**. Gazebo renders
> all sensors on one thread, so with the GUI open the simulated LiDAR achieved 5 Hz of
> its configured 10 Hz, which starves FAST-LIO into IMU-only dead reckoning between
> scans. Use `gz_gui:=false` and watch in RViz instead — RViz is nearly free.

---

### 6. All launch commands

#### Main entry points — one launch file, three worlds

```bash
ros2 launch rover_bringup sim_bringup.launch.py                       # arch_site_prep (default)
ros2 launch rover_bringup sim_bringup.launch.py world:=arch_indoor
ros2 launch rover_bringup sim_bringup.launch.py world:=erc_yard
```

| `world:=` | `arch_site_prep` | `arch_indoor` | `erc_yard` |
|---|---|---|---|
| what | ARCh Site Preparation, 25 × 25 m outdoor | ARCh Task 12 (Excavation & Autonomy), 10 × 4 m indoor | ERC Mars yard |
| contains | lander + ramp, rocks, 4 coloured 100 mm cubes | AprilTags 0–7 on the walls | ArUco poles, landmarks, terrain mesh |
| start pose (x, y, z) | (0, 0, 0.02) | (1.0, 0, 0.01) | (0, 0, 0.007) |
| package | `arch_missions` (`src/ARCh/arch_missions/worlds/`) | `arch_missions` | `erc_missions` (`src/ERC/erc_missions/worlds/`) |

Start somewhere else with `spawn_x/y/z/yaw` — e.g. ARCh Activity 1, down the lander
ramp: `world:=arch_site_prep spawn_x:=-2.20 spawn_z:=0.620`.

#### Stack switches

| argument | default | meaning |
|---|---|---|
| `nav` | `gseg` | `gseg`: FAST-LIO2 + ScanContext (SC-PGO) + GSeg3D ground segmentation + Nav2 (`nav2_params_ground.yaml`). `fdem`: FAST-LIO2 + ScanContext + FastDEM + Nav2 `rover_terrain_layer` (`nav2_params_terrain.yaml`). `zed` (ZED 2i only) is real-rover only |
| `ekf` | `false` | `false`: FAST-LIO publishes `odom → base_footprint`, `odom_relay.py` republishes `/Odometry` as `/odometry/local`. `true`: robot_localization EKF (FAST-LIO + wheels + IMU) owns it |
| `loop_closure` | `true` | SC-PGO / ScanContext → `map → odom`. `false`: an identity `map → odom` keeps the ground stack working |
| `navigation` | `true` | `false` = mapping + localisation only, drive it yourself |
| `map_saver` | `true` | 3-D map of each run → `~/rover_maps/sim/<date_time>/map.pcd` |
| `aruco` | `false` | Tag following (ported, **not yet verified in sim**, see §10) |
| `rviz` / `gz_gui` / `web_gui` | `true` | RViz / Gazebo GUI (**halves the LiDAR rate**) / browser GUI on `:8080` |
| `config_file` | `mid360_sim.yaml` | FAST-LIO tuning |
| `world` | `arch_site_prep` | any world listed in a competition package's `worlds/worlds.yaml` (table above) |
| `spawn_x/y/z/yaw` | the world's start pose | override the start pose |

`ros2 launch rover_bringup sim_bringup.launch.py --show-args` lists them all.

#### Common combinations

```bash
# Mapping + localisation only, no Nav2 — drive it yourself
ros2 launch rover_bringup sim_bringup.launch.py navigation:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/cmd_vel_key

# Headless, fastest simulation
ros2 launch rover_bringup sim_bringup.launch.py gz_gui:=false rviz:=false web_gui:=false

# Previous FastDEM terrain stack / EKF localisation / no loop closure
ros2 launch rover_bringup sim_bringup.launch.py nav:=fdem
ros2 launch rover_bringup sim_bringup.launch.py ekf:=true
ros2 launch rover_bringup sim_bringup.launch.py loop_closure:=false

```

> Teleop publishes to **`/cmd_vel_key`**, not `/cmd_vel`. It is a `twist_mux` input at
> priority 90, so it overrides Nav2 (priority 10) while the mux stays the single
> publisher of `/cmd_vel`.

#### Individual stages

Useful for restarting one layer while the rest keeps running in another terminal:

```bash
ros2 launch rover_bringup localization.launch.py publish_tf:=true downsample:=false  # FAST-LIO
ros2 launch rover_bringup loop_closure.launch.py                                     # SC-PGO
ros2 launch rover_bringup ground_navigation.launch.py                                # GSeg3D + Nav2
ros2 launch rover_bringup mapping.launch.py                                          # FastDEM (terrain)
ros2 launch rover_bringup navigation.launch.py                                       # Nav2 (terrain)
```

#### Add-ons — run after the stack is up

```bash
# AprilTag arena localisation (crater arena). With the ground stack or SC-PGO on,
# use world_frame:=map - odom already has a parent.
ros2 launch rover_bringup apriltag.launch.py sim:=true rviz:=true \
    tags_file:=$(ros2 pkg prefix arch_missions)/share/arch_missions/config/arena_tags.yaml

# Autonomous frontier exploration (uses the global costmap)
ros2 launch rover_exploration exploration.launch.py

# Coloured cube picker on its own (site_prep_mapping.launch.py starts it for you)
ros2 run arch_missions cube_detector.py --ros-args -p use_sim_time:=true -p reliable_qos:=true

# View just the robot model, no simulation
ros2 launch rover_description display.launch.py
```

#### Saved 3-D maps

Each run writes `~/rover_maps/sim/<date_time>/` — `map.pcd` (SC-PGO's loop-closed map,
frame `map`), `trajectory.tum` and `info.txt` — on Ctrl+C and every 60 s. With
`loop_closure:=false` it accumulates FAST-LIO's scans at 0.10 m instead.
`pcl_viewer map.pcd` or CloudCompare to view.

#### Regenerating the arenas

The worlds are generated by scripts, not hand-edited. Re-run these after changing
terrain, obstacles or target positions — each one also writes its own ground-truth YAML
used for scoring:

```bash
python3 src/ARCh/arch_missions/scripts/generate_arch_site_prep.py
python3 src/ARCh/arch_missions/scripts/generate_arch_indoor.py
python3 src/core/rover_simulation/scripts/generate_apriltag_models.py
tools/build.sh full --packages-select arch_missions
```

#### Helper scripts

```bash
bash tools/kill_stack.sh                 # stop every rover process, reliably
bash tools/clean_dds_shm.sh              # clear stale Fast DDS shared-memory segments
bash tools/record_nav_debug.sh           # record a Nav2 debug bag (MCAP)
```

Run the first two between runs. A stack killed with `SIGKILL` leaves `/dev/shm` segments
behind, and enough of them will wedge node startup — which shows up as Nav2 never
activating and no costmaps appearing.

---
