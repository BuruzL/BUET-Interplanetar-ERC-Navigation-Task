# Real rover (Jetson)

Commissioning, running, viewing and tuning the real rover. Install first: [INSTALL.md](INSTALL.md#jetson--real-rover).

### 3. Before the first drive (bench commissioning)

**Nothing on the CAN path has been run against the real motors yet.** Do this once, in
order, with the wheels off the ground.

1. **Dry run with no motors.** Everything except CAN runs on `mock_components`:
   ```bash
   ros2 launch rover_bringup real_bringup.launch.py use_mock_hardware:=true navigation:=false
   ```
   Open `http://<jetson-ip>:8081` and hold W/S (forward/back), A/D (strafe), Q/E
   (rotate). The wheels in RViz must do what you ask.
2. **CAN link.** `candump can0` shows replies from ids 1–8; the GUI's motor table shows
   online state, voltage, temperature and faults for all eight motors.
3. **Steering direction, one wheel at a time.** Launch for real, press **ARM**, then
   **Manual ctrl**, and jog one wheel to +20° (positive = left). Compare the real wheel
   with RViz. If they turn opposite ways, set `invert="true"` on that joint in
   `rover_description/urdf/ros2_control.xacro`. Joint values follow the URDF axes, so
   `invert` only describes how that motor is mounted.
4. **Drive direction.** Back on **Swerve ctrl**, command a slow forward speed. Any wheel
   turning the opposite way to RViz gets `invert="true"`.
5. **Gear ratio.** `steer_gear_ratio` / `drive_gear_ratio` are `1.0` in
   `ros2_control.xacro`. Jog a steering joint 90° and measure the real angle; if the
   drivers report motor-side instead of output-side position, set the ratio.
6. **Zero.** Steering zero is taken in software at activation (`zero_on_activate`):
   wherever the wheels point at start-up reads as 0°. Point them straight before
   launching, or press **Capture zero** to store a zero on the drivers (writes flash).
7. **Wheel odometry.** Drive exactly 2 m straight and compare with
   `ros2 topic echo /swerve_drive_controller/odom --field pose.pose.position`. More than
   ~2% off means the wheel radius or a gear ratio is wrong (see §6.1).

---

### 4. Running the rover

Start the sensors, then the stack. **Keep the rover still for the first ~10 s** —
FAST-LIO measures gravity and IMU bias while stationary.

```bash
# terminal 1 — lidar
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# terminal 2 — camera (only for AprilTags / cube detection)
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i camera_name:=zed2i

# terminal 3 — the rover
ros2 launch rover_bringup real_bringup.launch.py
```

Open the GUI at **`http://<jetson-ip>:8081`** (port 8080 belongs to the standalone
`wheel-control.service`). It is `wheel_control_gui` (the full swerve GUI) in its
**ros2_control backend**: it does not open `can0`, it drives and inspects the rover
through controller_manager / steadywin_hardware.

- **Enable / E-STOP stay the authority.** While the GUI is disabled or E-STOPped the
  hardware release (`/swervecontrol/estop`) is latched: no `cmd_vel` from anywhere moves
  a motor. `/e_stop` (the twist_mux lock) mirrors E-STOP.
- **Drive owner.** swerve / ackermann / crab / spin go out as `cmd_vel` on `/cmd_vel_web`
  through twist_mux to `swerve_drive_controller` (the same path as Nav2 and `/cmd_vel`);
  diff / manual / test bench switch to `manual_steer_controller` +
  `wheel_velocity_controller` and use the GUI's own kinematics. Idle for 0.25 s, the
  controller is put back in swerve mode so Nav2's Twists are plain velocities.
- **ROS 2 tab:** controllers (activate / deactivate), hardware interfaces, twist_mux
  inputs and which one wins, joints, motor telemetry, odometry, drivetrain log.
- **Explore** (header): starts `rover_exploration` frontier exploration; stops, and
  cancels every Nav2 goal, on Stop, Disable or E-STOP.
- Standalone: `ros2 run wheel_control_gui wheel_control_gui --backend ros2_control`
  (starts `drivetrain.launch.py` itself; `--mock-hardware` for no motors). Never run it
  next to `real_bringup`, which starts its own drivetrain and GUI.

**`wheel-control.service` and ROS both drive `can0`.** On real hardware
`real_bringup.launch.py` refuses to open the bus while that service is active; stop it
first with `sudo systemctl stop wheel-control.service`.

#### Easiest start: `rover_start`

```bash
ros2 run rover_bringup rover_start            # extra args (e.g. ekf:=false) are passed on
```

Checks what is connected and launches `real_bringup` accordingly:

| connected | what starts |
|---|---|
| Livox (± ZED) | `nav:=gseg|fdem`: FAST-LIO + SC-PGO + FastDEM + Nav2; ZED 2i as camera / depth only (positional tracking OFF, no TF) |
| no Livox | waits and starts the lidar stack by itself when the lidar answers; meanwhile **[z]** ZED 2i navigation · **[l]** lidar stack anyway · **[q]** quit |

It also offers to stop `wheel-control.service`.

#### Sensors, gates and the monitor (real_bringup)

- `real_bringup` starts the **Livox driver** (`lidar:=true`) and the **ZED 2i** (`zed:=true`) itself.
- **Nothing crashes when a sensor is missing.** The drivetrain, GUI and monitor always start. The
  lidar stack waits behind a **gate** (`sensor_gate.py`) that prints "LIVOX MID-360 DISCONNECTED",
  the Ethernet link state and what to do, and releases FAST-LIO → SC-PGO → FastDEM → Nav2 once
  `/livox/lidar` delivers.
- **`nav:=zed`**: ZED positional tracking ON, and the **patched zed_wrapper** publishes
  `map → odom → base_footprint` (`pos_tracking.base_frame: base_footprint`,
  `config/zed2i_localization.yaml`). No FAST-LIO / SC-PGO / FastDEM; Nav2 runs on
  `config/nav2_params_zed.yaml` (ZED odometry, global costmap in `map`, obstacles from the ZED
  depth cloud). The wrapper patch is `tools/patches/zed-ros2-wrapper_base_frame.patch`; re-apply
  with `git -C ~/ws_zed/src/zed-ros2-wrapper apply <patch>` and rebuild `zed_components`.
- **`system_monitor.py`** (`monitor:=true`) prints a start-up banner with the essential parameters,
  "✔ LIVOX CONNECTED", "✔ ZED 2i STARTED", "✔ DRIVETRAIN UP", "✔ NAV2 ACTIVE" … as each part comes
  up (or "✘ … LOST / NOT UP" with the reason), every ERROR/WARN from any node with a hint, and a
  status table every 15 s.

#### Launch combinations

| command | what you get |
|---|---|
| `real_bringup.launch.py` | Everything: drivetrain, GUI, FAST-LIO + EKF, SC-PGO, FastDEM, Nav2 |
| `real_bringup.launch.py navigation:=false` | Drive it yourself while mapping and localising |
| `real_bringup.launch.py loop_closure:=false` | No `map → odom` corrections |
| `real_bringup.launch.py gui:=false` | Headless |
| `real_bringup.launch.py rviz:=true` | RViz on the Jetson itself |
| `real_bringup.launch.py can_interface:=can1` | Another CAN interface |
| `real_bringup.launch.py use_mock_hardware:=true` | No CAN adapter: real controllers, GUI and TF on mock hardware |
| `real_bringup.launch.py wheel_odometry:=false` | EKF on FAST-LIO + Mid-360 gyro only (`ekf_lio_only.yaml`), for when the drive encoders are not in the loop |
| `real_bringup.launch.py ekf:=false` | **FAST-LIO only**, no EKF: FAST-LIO publishes `odom → base_footprint`, `odom_relay.py` republishes `/Odometry` as `/odometry/local` for Nav2, **adding the velocity** FAST-LIO leaves at zero (without it RPP crawled through every spot turn at 0.04 rad/s) |
| `drivetrain.launch.py` | ros2_control + twist_mux only (what the GUI starts in its ros2_control backend) |
| `real_bringup.launch.py nav:=zed` | ZED 2i navigation: ZED tracking + TF, Nav2 on `nav2_params_zed.yaml`, no lidar stack |
| `real_bringup.launch.py lidar:=false` / `zed:=false` / `monitor:=false` | do not start that sensor / the monitor here |

#### Mapping only

No ros2_control, EKF, FastDEM or Nav2. The Livox driver is started too
(`lidar:=false` if it already runs).

| command | what you get |
|---|---|
| `slam.launch.py` | Livox driver, robot_state_publisher, FAST-LIO publishing `odom → base_footprint`, SC-PGO / ScanContext (`map → odom`, `/aft_pgo_map`, octomap `/map`) |
| `slam.launch.py scan_context:=false` | FAST-LIO only; an identity `map → odom` keeps `map` usable in RViz |
| `lio_mapping.launch.py` | Livox driver, robot_state_publisher and FAST-LIO with TF |
| `... dummy_joints:=false` | Without the temporary zero joint states that make the wheels visible |
| `... rviz:=true` | RViz on the Jetson |

Save the FAST-LIO map with `ros2 service call /map_save std_srvs/srv/Trigger`; SC-PGO
keyframes go to `~/sc_pgo_data/`.

All arguments: `ros2 launch rover_bringup real_bringup.launch.py --show-args`

#### Start-up sequence

| t | what starts |
|---|---|
| 0 s | CAN link, `robot_state_publisher`, `controller_manager` → `joint_state_broadcaster`, `swerve_drive_controller` (active), `manual_steer_controller` (inactive) |
| 4 s | `twist_mux`, web GUI, suspension joint publisher |
| 8 s | EKF (`odom → base_footprint`) and FAST-LIO |
| 14 s | SC-PGO (`map → odom`) |
| 18 s | FastDEM |
| 24 s | Nav2 |

#### Add-ons, once the stack is up

```bash
ros2 launch rover_bringup apriltag.launch.py \
    tags_file:=$(ros2 pkg prefix arch_missions)/share/arch_missions/config/arena_tags.yaml   # arena frame
ros2 launch rover_exploration exploration.launch.py       # frontier exploration (Nav2 goals)
ros2 run arch_missions cube_detector.py               # manual cube picker, http://<jetson-ip>:8082
ros2 launch rover_description display.launch.py           # just the model in RViz
```

#### Nav2 with ground segmentation (`nav:=gseg`)

A separate lidar-mode Nav2 setup, following the Nav2
[ground consistency layer tutorial](https://docs.nav2.org/lyrical/tutorials/general_tutorials/navigation2_with_ground_consistency_layer/navigation2_with_ground_consistency_layer/):

```
ros2 launch rover_bringup real_bringup.launch.py              # this is now the DEFAULT stack
ros2 launch rover_bringup real_bringup.launch.py zed:=false   # same, without the ZED 2i
```

Defaults: `nav:=gseg|fdem ekf:=false nav:=gseg loop_closure:=true zed:=true`.
Global planning (bt_navigator, global costmap) runs in SC-PGO's loop-closed `map`
frame; the local costmap and controller stay in `odom`. `nav:=fdem` gives
the FastDEM stack (all in `odom`).

No FastDEM. GSeg3D (`ground_segmentation_ros2`) splits FAST-LIO's scan
(`/fastdem/input_cloud`: base_footprint, rover body removed, 0.10 m voxels) into
`/ground_segmentation/ground_points` and `/ground_segmentation/obstacle_points`.
Both costmaps use `nav2_ground_consistency_costmap_plugin::GroundConsistencyLayer`
on those clouds. Everything else is the default stack: Smac 2D, Regulated Pure Pursuit,
footprint, inflation.

**Global costmap (2026-10-15, local patches to the vendored plugin — see
`src/third_party/ground_seg/UPSTREAM.md`; settings in `config/nav2_params_ground.yaml`):**

- **Keeps its evidence:** no decay, no 15 m range cull, and not erased by recovery
  behaviours (`clearable: false` — the layer refuses even Nav2's `ClearEntireCostmap`,
  which calls `reset()` on every layer). With the upstream defaults a cell seen once
  faded out ~35 s later and every failed plan wiped the map, so the global costmap was
  only ever a blob around the rover. The local costmap keeps the fading behaviour.
- **Auto-grows:** it starts as a fixed 40 × 40 m window centred on the start and the
  layer enlarges it (Nav2's own resize, as the static map layer uses) whenever the
  rover comes within 10 m of an edge or a goal on `/goal_pose` (RViz *2D Goal Pose*) or
  `/aruco/follow_goal` lies outside — 10 m extra each time, up to 120 × 120 m. Nothing
  is lost: the evidence is stored by world position. (It used to be a rolling window,
  which forgot what scrolled out and could not plan to goals beyond ~20 m.) A goal sent
  only through the `navigate_to_pose` action that lies off the map makes the BT wait
  2 s and re-plan once (`GOAL_OUTSIDE_MAP`) instead of aborting.

| File | What |
|---|---|
| `launch/ground_navigation.launch.py` | segmentation + Nav2 (runs on its own on a live FAST-LIO stack) |
| `config/ground_segmentation.yaml` | GSeg3D: 0.5 m cells, 20° slope, 0.12 m ground tolerance |
| `config/nav2_params_ground.yaml` | the primary Nav2 file: obstacles 0.15–1.0 m above ground |
| `src/third_party/ground_seg/` | `ground_segmentation`, `ground_segmentation_ros2`, `nav2_ground_consistency_costmap_plugin` (dfki-ric) |

`nav:=fdem` gives the FastDEM stack (`rover_terrain_layer`, `nav2_params_terrain.yaml`).

#### Saved 3-D maps (every run)

Each launch of `real_bringup` / `slam.launch.py` saves its 3-D map into its own folder:

```
~/rover_maps/2026-10-01_12-30-05/
    map.pcd          SC-PGO's loop-closed map (binary PCD, x y z intensity, frame: map)
    trajectory.tum   the rover's path (TUM: t x y z qx qy qz qw)
    info.txt         source, frame, point count, start / save time
```

Written on **Ctrl+C**, and autosaved every 60 s, so a crash or power cut keeps the
latest copy (atomic writes, never a half-written file). With `loop_closure:=false` it
accumulates FAST-LIO's scans in `odom` at 0.10 m instead. View a map with
`pcl_viewer map.pcd`, CloudCompare, or `ros2 run pcl_ros pcd_to_pointcloud`.
FAST-LIO's own `test.pcd` saving is off (it overwrote one file and held every scan in RAM).

#### Competition missions

Mission launches live in the competition packages and run on the rover as they
do in simulation (`sim:=auto` picks the real rover on the Jetson build). ARCh:
[src/ARCh/README.md](../src/ARCh/README.md); competition-day steps:
[docs/ARCh/COMPETITION_DAY.md](ARCh/COMPETITION_DAY.md).

#### AprilTag following (ZED 2i)

```
ros2 launch rover_bringup real_bringup.launch.py zed:=true aruco:=true
```

Starts the ZED 2i (lidar mode: 15 fps grab, 10 Hz publish at 854x480, NEURAL_LIGHT depth, no
tracking) and loads `aruco_opencv` **into the ZED's own container** (zero-copy images). Tag
settings are in `config/aruco.yaml`: Limelight AprilTag **36h11**, `marker_size` 0.275 m (edge
of the black square). `aruco_follower.py` tracks tag **4** in the `map` frame and, from the start
(`aruco_follow:=false` for tracking only), sends Nav2 goals that stop with a **0.4 m gap**
between the rover's front and the tag. It cancels the goal if the tag is lost for 2 s, and only
drives while the GUI is Enabled. Live changes go through `ros2 param set /aruco_follower
follow_distance 0.3` and `ros2 service call /aruco_follower/enable std_srvs/srv/SetBool
"{data: false}"`. Foxglove shows the detector view (`/foxglove/tag_view/compressed`, 424 px
JPEG, only while watched), the tag pose and the follow goal.

`body_mask.py` removes the rover's own wheels and arms from ground segmentation's obstacles
before Nav2, so the rover no longer "stands in an obstacle". The global costmap starts at
40 x 40 m and auto-grows (see the ground-segmentation section). To debug navigation, record with `tools/record_nav_debug.sh` (MCAP that opens in
Foxglove).

DDS is local-only on the rover (`~/Scripts/cyclonedds.xml`, loopback). Remote viewing is
Foxglove; the network config is kept as `~/Scripts/cyclonedds_network.xml`.

#### Viewing from a laptop: Foxglove

`real_bringup` and `slam.launch.py` start `foxglove_bridge` on
**ws://&lt;jetson-ip&gt;:8765** (`foxglove:=false` to leave it off). The laptop
connects over one WebSocket and is not a DDS participant. When Wi-Fi is slower
than the data, the bridge drops messages for that client instead of slowing the
rover down.

1. Foxglove (desktop app or app.foxglove.dev) → **Open connection** →
   **Foxglove WebSocket** → `ws://192.168.0.186:8765`.
2. **Layout → Import from file** →
   `src/core/rover_bringup/foxglove/rover_drive_layout.json`, copied to the laptop with
   `scp intp@192.168.0.186:~/rover_ws/src/core/rover_bringup/foxglove/rover_drive_layout.json .` (mission layouts: `src/ARCh/arch_missions/foxglove/`)

View only. The bridge offers exactly these topics; everything else is refused
(`topic_whitelist` in `launch/foxglove.launch.py`):

| Topic | What |
|---|---|
| `/tf`, `/tf_static` | frames |
| `/foxglove/lidar/map` | SC-PGO map `/aft_pgo_map`, throttled to 0.5 Hz; subscribed on the Jetson only while shown |
| `/scan` | laser scan (ZED depth → 2-D) |
| `/global_costmap/costmap`, `/local_costmap/costmap` (+ `_updates`) | Nav2 costmaps |
| `/local_costmap/published_footprint`, `/plan`, `/local_plan` | footprint, global and local path |

#### Driving without the GUI

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/cmd_vel_key
```

#### Stopping everything

```bash
~/rover_ws/tools/kill_stack.sh
```

---

### 6. Tuning reference

#### 6.1 Drivetrain geometry — `rover_description/urdf/rover.urdf.xacro`

The `MEASURED DRIVETRAIN GEOMETRY` block at the top of the file:

| | value |
|---|---|
| wheel radius over the treads | **112.5 mm** (solid body 105 mm) |
| wheel width | 120 mm |
| track, FL–FR wheel centre to centre | **704.15 mm** (outer faces 824.15, inner faces 584.15) |
| wheelbase, FL–BL wheel centre to centre | **893.22 mm** |
| steering axis | directly above each wheel centre; each steering plate directly under its suspension rocker |
| axles relative to `base_footprint` | front +0.373 m, rear −0.520 m (not symmetric) |

Change the URDF and restart — no controller YAML to keep in sync. If tread wear changes
the rolling radius, `wheel_radius` in `rover_bringup/config/swerve_controllers.yaml`
overrides the URDF value.

#### 6.2 EKF and sensor covariances

The EKF weighs each input by the covariance it publishes. These values are set from
measurements, not left at defaults:

| input | covariance | why |
|---|---|---|
| FAST-LIO position | floor **4e-4 m²** (2 cm) — `publish.pose_cov_floor_position` in `mid360.yaml` | FAST-LIO's internal covariance (~4e-8 m²) is far too small to fuse; with it the EKF snapped to every scan. Published FAST-LIO2 accuracy on a Mid-360 is 6.0 cm mean APE RMSE (TIERS dataset, OptiTrack) and 11.2 cm over UAV flights; that error accumulates, while scan-to-scan noise is a few mm. 2 cm lets the EKF average a few scans without lagging. |
| FAST-LIO orientation | floor **1e-5 rad²** (0.18°) | FAST-LIO heading error is ~0.03°/m |
| wheel vx, vy | **2.5e-3 (m/s)²** (5 cm/s) — `twist_covariance_diagonal` in `swerve_controllers.yaml` | the GIM 15–16 bit encoders behind the gearboxes are far finer than needed; the error is slip (~5% on loose ground) and tread compression (~2% of radius) |
| wheel yaw rate | **1e-2 (rad/s)²** | swerve modules scrub in turns, so the IMU gyro leads on heading |
| EKF process noise x, y, yaw | **1e-4** (z, roll, pitch 1e-3) | these states are integrated from well-measured velocities; large values made the filter ignore its own prediction |

**On the real rover, check the wheel odometry first (§3 step 7).** If the rover slips a
lot on the arena surface, raise the wheel `vx, vy` variance (e.g. to `1e-2`) so the EKF
leans more on FAST-LIO. If the pose looks steppy at 10 Hz, lower the FAST-LIO position
floor's influence by raising it (e.g. `1e-3`); if it lags behind the real rover after
fast moves, lower it (e.g. `1e-4`).

#### 6.3 Controller smoothing — `rover_bringup/config/swerve_controllers.yaml`

`max_linear_accel` (1.5 m/s²), `max_angular_accel` (3.0 rad/s²), `max_steer_rate`
(5.0 rad/s), `steer_ready_tolerance` (0.14 rad), `cmd_timeout` (0.5 s). Lower the
accelerations for gentler starts; lower `max_steer_rate` if the steering motors slam.

**The four modules always form one rigid-body motion** (2026-10-15,
`rover_control/include/rover_control/swerve_kinematics.hpp`, unit-tested). Before, each
module was held, flipped, slewed and drive-gated on its own, so the wheels passed through
sets with no common centre of rotation (front-left +45° while front-right −45°) and
fought each other. Now:

| | how | parameter |
|---|---|---|
| angles | all four from the same twist; each module only picks the nearer of its two equivalent solutions (a, +v) / (a ± 180°, −v) | — |
| ±90° boundary | clamp at `steer_limit` (±86°) up to the hysteresis instead of swinging 180° | `flip_hysteresis` 0.17 rad |
| steering slew | all modules move together and arrive together | `max_steer_rate` |
| drive | ONE factor for all wheels from the worst steering error: full speed within 6°, held beyond 20° | `steer_full_align` 0.10, `steer_gate` 0.35 rad |

Measured in simulation over six goals: the wheels stayed within 0.2° (median) / 2.0°
(95th percentile) of one rigid-body motion while driving.

#### 6.4 Nav2 — three standalone files in `rover_bringup/config/`

| file | stack | used by |
|---|---|---|
| `nav2_params_ground.yaml` | **primary**: ScanContext + FAST-LIO + ground segmentation | `nav:=gseg` (default) |
| `nav2_params_terrain.yaml` | FAST-LIO + FastDEM | `nav:=fdem` |
| `nav2_params_zed.yaml` | ZED 2i odometry + RTAB-Map (no lidar) | `nav:=zed` |

Hand-maintained (no generators). They share the controller, planner, footprint and
behaviours: when you tune one of those, change it in all three. Each names its own
behaviour tree (`default_nav_to_pose_bt_xml`), which `navigation.launch.py` now honours —
it used to force `navigate_to_pose_terrain.xml`, so the ZED stack never got its own tree.

| parameter | value | note |
|---|---|---|
| `footprint` | ±0.53 m × ±0.43 m rectangle, padding 0 | measured outline, clearance included |
| local costmap | 4 × 4 m rolling, 0.1 m | follows the rover |
| global costmap | 20 × 20 m fixed, centred on the start (`nav:=gseg`: 40 × 40 m, auto-grows to 120 × 120 m) | terrain stack: goals further than ±10 m from the start cannot be planned |
| planner | **Smac 2D** + `simple_smoother` + `sg_smoother` | no heading in the search: no cusps, no 3-point turns, no hook at the goal |
| path follower | **Regulated Pure Pursuit**, 20 Hz, forward only, 0.40 m/s | (vx, ωz) only, never sideways; arcs ≥ ~0.6 m keep every module well inside ±90° |
| heading | **spot turns** (`use_rotate_to_heading`, 0.4 rad/s) when the path is > 35° off, and to the goal yaw | |
| goal tolerance | 0.35 m, 0.35 rad | |
| global inflation | 1.0 m, scaling 3.0 | a cost gradient so paths keep to the middle of free space |
| velocity smoother | 50 Hz, open loop | |

---

### 7. Troubleshooting

| symptom | check |
|---|---|
| GUI shows no live data | reload the page; `curl http://localhost:8081/api/state` should return JSON |
| `swerve_drive_controller` fails to configure | its log says why (`drivetrain geometry: …`) — usually the URDF did not load |
| motors do not respond | `ip -details link show can0` (UP, 1000000), `candump can0`, GUI motor table faults, `swerve_drive_controller` active, E-STOP released, `wheel-control.service` stopped |
| no `odom → base_footprint` | `ros2 node list` shows `ekf_filter_node_odom` and `laser_mapping`; `ros2 topic hz /Odometry` (~10 Hz); Livox driver running |
| FAST-LIO does not start / "No point" | lidar IP and host IP in `MID360_config.json`; `ros2 topic hz /livox/lidar` |
| pose drifts right after start | the rover moved during the first ~10 s — restart standing still |
| FAST-LIO drifts / `/Odometry` lags seconds behind | CycloneDDS `AllowMulticast` must be `spdp` (§2.6); `ros2 topic hz /livox/imu` should be 200 Hz |
| Nav2 plans but the rover does not move | `ros2 topic echo /cmd_vel_nav`; is a higher-priority input (GUI, joystick) still publishing? is `/e_stop` true? is `swerve_drive_controller` the active controller? |
| "Start occupied" | the rover is inside an inflated obstacle; CrabWalk recovery should slide it out |
| wheels steer the wrong way | §3 steps 3–4 (`invert`) |

`tools/kill_stack.sh` stops every node of the stack, including Python nodes a plain
`pkill` misses. `tools/clean_dds_shm.sh` removes stale DDS shared-memory segments after
a crash (it refuses while nodes are running).

---
