# Architecture

How the stack fits together - the same on the real rover and in simulation.

### 7. What each package does

#### Our packages

| package | language | what it does |
|---|---|---|
| **`rover_description`** | URDF | The robot model: 4-wheel swerve drivetrain with the **measured** real-rover geometry and sensor mounts (one description for the real rover and Gazebo), Livox Mid-360, ZED 2i, IMU. Every TF frame and the Gazebo sensor plugins |
| **`rover_control`** | C++ | **`swerve_drive_controller`** — the ros2_control base controller for the 4-wheel ±90° swerve, shared with the real rover (swerve / spot / crab / ackermann modes, wheel odometry on `~/odom`). `config/controller.yaml` is its sim configuration. Also the EKF and `twist_mux` configs. (`controller.py` / `odom.py` are the retired Python versions, no longer launched) |
| **`rover_simulation`** | Python | Gazebo worlds and their generator scripts, the gz↔ROS bridge, AprilTag models, sim-only helper nodes |
| **`rover_bringup`** | launch | All launch files, Nav2 parameters (`nav2_params_ground.yaml` primary, `nav2_params_terrain.yaml`), GSeg3D config, behaviour tree, RViz configs. Helper nodes: `body_mask.py` (rover body out of the Nav2 obstacles), `odom_relay.py`, `map_saver_3d.py`, `aruco_follower.py` |
| **`rover_exploration`** | Python | `cube_detector.py`, `apriltag_localizer.py`, `frontier_explorer.py` (with a `~/status` topic) |
| **`rover_behaviors`** | C++ | **CrabWalk** — a custom Nav2 recovery. Slides the holonomic base sideways out of a lethal cell while holding heading |
| **`rover_terrain_layer`** | C++ | Costmap plugin turning FastDEM's slope / step / roughness into cost (`nav:=fdem`) |

#### Third-party, vendored in `src/third_party/`

| package | what it does |
|---|---|
| **`FAST_LIO`** | FAST-LIO2 LiDAR-inertial odometry — **local** localisation. Publishes `/Odometry`, `/cloud_registered_body` and (with `ekf:=false`) `odom → base_footprint`. Local changes: gravity-aligned `odom`, a **self filter** box that drops the rover body before mapping, async publishers, and `pc2_to_livox.py` for the simulated cloud |
| **`SC-PGO`** | ScanContext + pose-graph optimisation — **global** localisation. Publishes `map → odom` at 50 Hz and `/aft_pgo_map` |
| **`ground_seg/`** | dfki-ric `ground_segmentation` (GSeg3D), `ground_segmentation_ros2`, `nav2_ground_consistency_costmap_plugin` (with a local `clearable` parameter — `ground_seg/UPSTREAM.md`) |
| **`FastDEM`** | Elevation mapping (`nav:=fdem` only) |

#### External

`navigation2` (Nav2, incl. the Smac planners and Regulated Pure Pursuit), `robot_localization`, `twist_mux`,
`ros_gz_*`, `gz_ros2_control`, `grid_map`, `apriltag_ros`. `livox_ros_driver2` in its own
workspace — see [section 3](#3-build-the-livox-driver-separate-workspace--do-this-first).

---

### 8. How the pieces fit together

#### Perception and state (default stack)

```
Livox Mid-360 (Gazebo) ─► pc2_to_livox ─► FAST-LIO2 ─► odom → base_footprint   (LOCAL)
                                              │      └► /Odometry ─► odom_relay ─► /odometry/local
                                              │
                                              ├► SC-PGO / ScanContext ─► map → odom   (GLOBAL)
                                              │
                                              └► /cloud_registered_body (base_footprint, rover removed)
                                                     │
                                         GSeg3D ground_segmentation
                                           ├► /ground_segmentation/ground_points
                                           └► /ground_segmentation/obstacle_points ─► body_mask
                                                     │              └► .../obstacle_points_masked
                                                     ▼
                         Nav2 ground consistency layer (local costmap in odom, global in map)
```

#### The ground consistency layer, and the global-costmap fix

The layer keeps, per 10 cm cell, *evidence*: ground points add "free", obstacle points
add "occupied". A cell becomes LETHAL once it has enough obstacle evidence
(`nonground_occ_thresh`) and P(obstacle) = obstacle / (ground + obstacle) is above
`nonground_prob_thresh`, unless the obstacle is lower than `min_clearance` (0.15 m) or
higher than `robot_height` above the local ground.

With the stock settings the **global costmap never grew** — it was only ever a blob
around the rover. The causes, all fixed in `config/nav2_params_ground.yaml` (and the vendored layer):

| cause | effect | fix (global costmap only) |
|---|---|---|
| evidence × `ground_decay` 0.80 / `nonground_decay` 0.93 every update | at the global costmap's 1 Hz a cell seen once was gone ~35 s later; passed obstacles vanished | `ground_decay: 1.0`, `nonground_decay: 1.0` |
| `max_data_range: 15` deletes cells further than 15 m from the rover | nothing far away survived | `max_data_range: 0.0` (off) |
| the BT calls `ClearEntireCostmap` on the global costmap whenever planning fails | every failed plan wiped the whole map (measured: 187 m² known → 27 m²) | new layer parameter `clearable: false`: the layer also keeps its evidence in `reset()`, which Nav2's clear service calls on every layer without asking `isClearable()` (verified: 235 m² before and after a clear) |
| the costmap is a fixed-size grid; nothing in Nav2 resizes it without a static map | nothing outside the window was recorded, and goals past it failed ("goal outside map bounds") | **auto-grow** (below) |

The **local** costmap keeps the decaying behaviour — it is a sensor window. Wrong
global evidence is still corrected: seeing a cell as ground again lowers its
P(obstacle). Measured in the site-prep arena after the fix: the global costmap grew
monotonically (195 → 425 m² over a 4-goal, ~35 m loop) and never shrank.

**Auto-grow.** The global costmap starts as a 40 × 40 m window centred on the start
(`map` origin) and the ground layer enlarges it — only the sides that need it — when:

- the rover comes within `grow_margin` (10 m) of an edge, or
- a goal published on `goal_topics` (`/goal_pose` from RViz's *2D Goal Pose*,
  `/aruco/follow_goal`) lies outside, plus `goal_margin` (5 m).

It grows by an extra `grow_step` (10 m) each time, up to `grow_max_size` (120 × 120 m),
using Nav2's own resize (the one the static map layer uses). The layer's evidence is
stored by world position, not by grid cell, so nothing is lost when the grid grows
(measured: known area 62 → 99 m² across three resizes). Evidence beyond the window is
kept (within 120 m of the map centre) and appears once the window reaches it. A robot
pose far outside the map — a localisation jump, not driving — does not trigger growth.

Goals sent only through the `navigate_to_pose` **action** (scripts, the frontier
explorer) are not visible to the layer. If such a goal is off the map, the planner
returns `GOAL_OUTSIDE_MAP` and the behaviour tree waits 2 s and re-plans once instead
of aborting; the rover-driven growth usually covers it by then. For far goals, use
*2D Goal Pose* / `/goal_pose`.

**Nav2 parameter files** (`src/core/rover_bringup/config/`, hand-maintained, standalone):

| file | stack |
|---|---|
| `nav2_params_ground.yaml` | **primary**: ScanContext + FAST-LIO + ground segmentation (`nav:=gseg`, the default) |
| `nav2_params_terrain.yaml` | FAST-LIO + FastDEM (`nav:=fdem`) |

They share the controller, planner, footprint and behaviours — change those in both.
(The real workspace has a third, `nav2_params_zed.yaml`.) `navigation.launch.py` takes
the behaviour tree from the file's own `default_nav_to_pose_bt_xml`.

#### Base controller: keeping four ±90° modules consistent

The steering modules turn only ±90° (wires). The old sim controller (`controller.py`)
solved each wheel on its own every message; the real rover's C++ controller then held,
flipped, slewed and gated each module **independently**. Either way the four wheels
regularly passed through sets that are not one rigid-body motion — e.g. front-left
+45° while front-right is −45° in the middle of a forward move — so they fought each
other, and a module could swing the long way toward its stop.

`swerve_drive_controller` now keeps the four modules on **one instantaneous centre of
rotation** at all times (`rover_control/include/rover_control/swerve_kinematics.hpp`,
unit-tested in `test/test_swerve_kinematics.cpp`):

1. every module angle comes from the **same twist**; each module only picks which of
   its two equivalent solutions — (a, +v) or (a ± 180°, −v) — is nearer where it is
   now, which never changes the motion. A direction wobbling around ±90° clamps at the
   ±86° limit (up to `flip_hysteresis`, 10°) instead of swinging 180°;
2. steering moves are **slewed together** (`max_steer_rate` for the module with the
   furthest to go), so all modules start and finish a swing at the same time;
3. the drive is scaled by **one factor for all wheels** from the worst steering error:
   full speed within `steer_full_align` (6°), stopped beyond `steer_gate` (20°). That
   is the same as scaling the twist, so the wheels never push against each other while
   they re-aim;
4. steering never commanded past `steer_limit` (1.50 rad = ±86°).

Measured in the site-prep arena over six goals: while driving, the four wheels deviated
from one rigid-body motion by 0.2° median, 2.0° at the 95th percentile, and more than
10° in 0.1 % of samples. Tuning: `src/core/rover_control/config/controller.yaml` (sim) —
the same parameters as `swerve_controllers.yaml` on the rover.

The simulated steering joints are limited to **6 rad/s, 30 Nm** in the URDF (the real
servos measured 5.6 rad/s). At the previous 2 rad/s the modules lagged > 1 rad on every
big swing and the controller, correctly, held the drive waiting for them.

#### Planner + follower for a spot-turning ±90° swerve

| | choice | why |
|---|---|---|
| global planner | **Smac 2D** (`cost_travel_multiplier` 3) + `simple_smoother` + `sg_smoother` | no heading in the search: **no cusps, no 3-point turns, no hook** at the goal; keeps to the middle of free space |
| path follower | **Regulated Pure Pursuit**, forward only | commands only (vx, ωz), never sideways velocity; arcs no tighter than ~0.6 m keep every module well inside ±90°; slows in tight curves and near obstacles |
| heading | **spot turns** (`use_rotate_to_heading`) | when the path heads > 35° away (start, sharp corner) and to reach the goal yaw: one fixed, consistent wheel set, 0.4 rad/s |
| odometry for Nav2 | `odom_relay.py` adds the **velocity** to FAST-LIO's `/Odometry` | FAST-LIO publishes pose only. With zero velocity, RPP capped every spot turn at 0.04 rad/s (`max_angular_accel` × 0.05 s on top of "measured" 0), the progress checker gave up after 15 s and the recoveries that followed wrecked localisation. RPP's own `max_angular_accel` is now 8 (off); the velocity smoother and the base controller shape acceleration |
| goal tolerance | 0.35 m, 0.35 rad | |

What was tried and rejected: **MPPI (Omni)** sampled sideways velocity and tight
spins every cycle, which put module directions across ±90° — the wheels hunted and
swung toward their stops. **Smac Hybrid-A\* (Reeds-Shepp)** gave smooth arcs but
changed heading with forward/reverse **cusps** (V-shaped kinks) and hooked at the end
to meet the goal yaw; Jazzy's Smac cannot ignore the goal heading. Neither is in the
parameter files any more (see git history for their tuning).

#### Velocity command chain

```
controller_server ─┐
behavior_server   ─┴→ /cmd_vel_ctrl → velocity_smoother → /cmd_vel_nav (prio 10)  ┐
teleop_twist_keyboard ─────────────────────────────────→ /cmd_vel_key (prio 90)   │
teleop_twist_joy      ─────────────────────────────────→ /cmd_vel_joy (prio 100)  ├→ twist_mux
sim web GUI           ─────────────────────────────────→ /cmd_vel_web (prio 110)  ┘
                                                    twist_mux → /swerve_drive_controller/cmd_vel
```

`twist_mux` is the final arbiter and the only publisher of the base controller's
command, `/swerve_drive_controller/cmd_vel` (as on the real rover). Every command
topic is `geometry_msgs/Twist`. There is no collision monitor: obstacle avoidance is the
costmaps' job.

#### TF tree

```
map ──► odom ──► base_footprint ──► base_link ──► sensors
 │        │
SC-PGO   FAST-LIO (ekf:=false, default)  or  EKF: FAST-LIO + wheel odometry + IMU (ekf:=true)
```

Exactly one node publishes `odom → base_footprint`. Nav2 reads `/odometry/local` either
way. In the ground stack, `bt_navigator` and the global costmap work in `map` (loop
closed); the local costmap and the controller stay in `odom`, so they never jump when a
loop closes.

#### Startup order (`sim_bringup.launch.py`)

| at | stage |
|---|---|
| 0 s | Gazebo, `swerve_drive_controller`, twist_mux (+ EKF with `ekf:=true`) |
| 30 s | FAST-LIO + `odom_relay` (waits for the rover to settle before estimating gravity) |
| 38 s | SC-PGO / ScanContext |
| 40 s | 3-D map saver |
| 46 s | GSeg3D + `body_mask` + Nav2 (`nav:=gseg`), RViz |
| 44 / 52 s | FastDEM / Nav2 (`nav:=fdem`) |

---

## On the real rover

#### 5. How it works

##### 5.1 Localisation and TF

```
map ──(SC-PGO: loop-closure corrections, jumps when a loop closes)──> odom
odom ──(EKF: robot_localization, 30 Hz, smooth)──> base_footprint
base_footprint ──(robot_state_publisher: URDF)──> base_link, livox_frame, imu_link,
                                                  zed2i_*, suspension, steering mounts, wheels
```

The **EKF** (`rover_control/config/dual_ekf.yaml`) is the only publisher of
`odom → base_footprint`, and publishes `/odometry/local` for Nav2. It fuses:

| input | topic | what is used |
|---|---|---|
| FAST-LIO2 | `/Odometry` | absolute pose (x, y, z, roll, pitch, yaw) — the drift-free anchor |
| wheel odometry | `/swerve_drive_controller/odom` | body velocity (vx, vy) and yaw rate — smooth, high rate |
| Mid-360 IMU | `/livox/imu` | angular velocity — the best short-term heading |

FAST-LIO's own TF is switched off (`tf_en: false` in `mid360.yaml`) so there is exactly
one publisher. FAST-LIO poses arrive 0.1–0.5 s late; the EKF keeps a 1 s history and
**re-applies them at their own timestamp** (`smooth_lagged_data`), so late poses do not
yank the estimate.

**Nav2 runs entirely in `odom`** (both costmaps and the planner). SC-PGO's `map` frame
is for long-term consistency and for anything that wants a loop-closed pose; because it
can jump when a loop closes, nothing that drives the rover depends on it.

FastDEM builds its robot-centric elevation map from FAST-LIO's deskewed scan
(`/cloud_registered_body`, downsampled) in `base_footprint`.

##### 5.2 Who controls the wheels

Every velocity command is **`geometry_msgs/Twist`** (never `TwistStamped`). `twist_mux`
is the only thing that commands the drivetrain: the highest-priority input still
publishing wins, and an input counts as gone 0.5 s after it stops.

| priority | topic | source |
|---|---|---|
| 110 | `/cmd_vel_web` | web GUI |
| 100 | `/cmd_vel_joy` | joystick |
| 90 | `/cmd_vel_key` | keyboard |
| 20 | `/cmd_vel_mission` | `rover_mission` FinalApproach (precise dig / dump positioning) |
| 10 | `/cmd_vel_nav` | Nav2 (after its velocity smoother) |
| 255 (lock) | `/e_stop` (`std_msgs/Bool`) | blocks everything |

```
controller_server ─┐
behavior_server  ──┴─> /cmd_vel_ctrl ─> velocity_smoother ─> /cmd_vel_nav ─┐
teleop_twist_keyboard ─────────────────────────────────────> /cmd_vel_key ─┤
teleop_twist_joy ──────────────────────────────────────────> /cmd_vel_joy ─┼─> twist_mux ─> /swerve_drive_controller/cmd_vel
wheel_control_gui ─────────────────────────────────────────> /cmd_vel_web ─┘
```

There is no collision monitor: obstacle avoidance is done by the costmaps
(`rover_terrain_layer` + inflation).

The GUI publishes **nothing** while you are not touching it, so Nav2 drives whenever
you let go; press a key or drag the pad and the GUI takes over at once. `ackermann` and
`crab` reuse Twist fields for angles, so the GUI switches the controller into your mode
when you start driving and back to `swerve` ~0.25 s after you stop — before Nav2 can
win the mux — so Nav2's commands are never misread as steering angles.

##### 5.3 Drivetrain

`swerve_drive_controller` reads the steering-axis positions, wheel radius and joint
directions **from `robot_description`** when it starts and logs them
(`drivetrain geometry from robot_description …`). It slew-limits speed and steering,
holds the drive until every module has reached its angle, and zeroes the drive after
0.5 s without commands (angles are held).

Joint values are in **URDF coordinates**: the steering axes point down (−z) and the left
axles point −y, so a left turn is a *negative* steering joint value and forward is a
*negative* left-wheel velocity. The controller and GUI convert, so RViz always shows the
wheels as they really are.

---

## Troubleshooting (simulation)

**`livox_ros_driver2` not found when building**
You did not source the Livox workspace, or you sourced it after this workspace. Source
`~/ws_livox/install/setup.bash` in the shell **before** building, in every terminal.

**Nav2 never activates, no costmaps appear**
Stale Fast DDS shared-memory segments. Stop everything and clear them:

```bash
bash tools/kill_stack.sh
bash tools/clean_dds_shm.sh
```

**Simulation is slow / the rover's pose visibly wobbles**
Close the Gazebo GUI (`gz_gui:=false`). It renders on the same thread as the simulated
sensors and halves the LiDAR rate, which starves FAST-LIO into dead reckoning between
scans. Check the real-time factor with `gz stats` — below ~0.6 and the sensors are
starved.

**Global costmap stays small / disappears behind the rover / does not grow**
Check you are on `nav:=gseg` (`nav2_params_ground.yaml`): the
planner log must show `GroundConsistencyLayer initialized ... clearable=false` and
`GroundConsistencyLayer auto_grow ON` for `global_costmap`, and `growing the costmap
...` whenever it grows.

**Rover crawls round on the spot at the start of every goal, then "Failed to make progress"**
`/odometry/local` has no velocity. With `ekf:=false` it must come from `odom_relay.py`
(`ros2 topic echo /odometry/local --field twist.twist` is non-zero while moving).

**Obstacles in the costmap sit next to the real rocks, not on them**
That is localisation drift, not the costmap: see §10 "Lidar mount".

**Rover sits in its own obstacle / "Start occupied"**
`body_mask.py` removes the rover body from the obstacle points (box
`[-0.83,-0.59,-0.20]..[0.58,0.59,1.00]` m in `base_footprint`). Check
`/ground_segmentation/obstacle_points_masked` in RViz around the rover.

**`numpy.core.multiarray failed to import` from `cv2`**
A pip NumPy 2.x in `~/.local` shadows the system NumPy 1.26 that Ubuntu's OpenCV was
built against. `pip uninstall numpy` (the `~/.local` one), or run with
`PYTHONNOUSERSITE=1`. The default stack does not use `cv2`; `tag_view.py` and the
plotting tools do.

**`ros2 launch` cannot find the package**
`source install/setup.bash` in that terminal.

**A Python node does not start after you added it**
`--symlink-install` runs the file directly, so it must be executable:
`chmod +x src/<pkg>/scripts/<file>.py`, then rebuild that package.

**The rover does not move under teleop**
Publish to `/cmd_vel_key`, not `/cmd_vel` — `/cmd_vel` belongs to `twist_mux`.

**Gazebo shows a black window or `libEGL` warnings**
Usually harmless in a VM or over remote desktop. If the simulation will not render at
all, force software rendering: `export LIBGL_ALWAYS_SOFTWARE=1` (expect a very low
real-time factor).

---

## Known limitations

### Simulation


- **Localisation with the real lidar mount.** The simulated Mid-360 is mounted exactly as
  on the rover (centred, 0.83 m up, upside down and tilted 20°, measured 2026-09-30). The
  six-goal site-prep test (~40 m, five spot turns) completed 6/6 and ended 0.39 m / 3.0°
  from ground truth. Before the spot-turn fix (`odom_relay.py` velocity) FAST-LIO
  diverged at a spot turn — that was the 0.04 rad/s crawl and the recoveries it
  triggered. From this mount the lidar sees mostly nearby ground in Gazebo (median
  range 1.8 m, 2 % of returns beyond 10 m, lateral translation constraint 0.021 against
  0.84 vertical), so expect more drift in open areas. Worth checking on the hardware: a
  360° spot turn in the open, comparing `odom → base_footprint` before and after.
- **Simulation speed.** Real-time factor is ~0.9 in the site-prep arena but ~0.15 in
  `erc_yard` (Gazebo physics bound on one core). Rates and timeouts are in sim time.
- **Tag following** (`aruco:=true`, `aruco.launch.py`, `aruco_follower.py`) is ported
  from the real workspace but **not verified in simulation**: in the first test the
  AprilTag fallback detector received camera_info but no synchronised images from the
  restamped 2 Hz camera. `aruco_opencv` (`sudo apt install ros-jazzy-aruco-opencv
  ros-jazzy-aruco-opencv-msgs`) is used instead of apriltag_ros when installed.
- `controller_server` logs the "inflation radius smaller than circumscribed radius"
  error on startup — deliberate (thin local inflation); RPP's collision check uses the
  full footprint.
- The base-controller fix lives in this workspace only. The real workspace's
  `rover_control` still has the per-module version — copy `swerve_kinematics.hpp`,
  `swerve_drive_controller.{hpp,cpp}` and the `steer_full_align` / `steer_gate`
  parameters across when ready.

---

### Real rover


- **Not yet run on the real motors.** `invert` flags and gear ratios are unverified (§3).
- **EKF tuning is from simulation and published data**; expect to adjust the wheel
  covariance once real wheel slip on the arena surface is known (§6.2).
- **LiDAR degeneracy.** In open, flat areas with little vertical structure (e.g. right
  in front of a sloped lander ramp in simulation) FAST-LIO drifted ~0.25 m sideways per
  1.5 m driven; elsewhere its distance error measured ≤3%. The EKF follows FAST-LIO in the long run, by
  design, because wheels slip in regolith.
- **Chassis in the scan.** The upside-down Mid-360 on its front shaft sees the shaft,
  wheel modules and rocker arms. Under 0.5 m FAST-LIO drops them (`blind`); for the
  costmap, `cloud_downsample.py` drops every point inside the rover box
  (`self_box_min` / `self_box_max`, default x −0.80..0.55, y ±0.50, z −0.15..1.20 m in
  `base_footprint`) before FastDEM. FAST-LIO still sees returns between 0.5 and 0.8 m.
- **Nav2 inflation** is 0.70 m, just above the 0.694 m lethal band
  (`robot_radius` + `footprint_padding`): to pass closer to obstacles lower those two,
  not the inflation.
- `arena_tags.yaml` is a placeholder until the organisers' schematic is known.
- **Spot turns and FAST-LIO.** Heading is now changed by spot turns (0.4 rad/s). In
  simulation, with the measured Mid-360 mount, a six-goal run with five spot turns
  ended 0.39 m / 3° from ground truth. (An earlier divergence turned out to be the
  0.04 rad/s spot-turn crawl caused by zero odometry velocity, fixed in
  `odom_relay.py`.) Still worth a check on the rover: a 360° spot turn in the open,
  comparing `odom → base_footprint` before and after.
- MPPI, Theta* and Hybrid-A* were removed from the parameter files (their tuning is in
  git history). MPPI's Omni model sampled sideways
  velocity and tight spins that pushed modules across ±90°; Hybrid-A* (Reeds-Shepp)
  turned with forward/reverse cusps and hooked at the goal.

---
