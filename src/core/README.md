# src/core — the rover, shared by every competition

Nothing in here knows which competition it is in. Competition packages
(`src/ARCh`, `src/ERC`, `src/ARC`) build their missions on top of these.

| Package | Language | What it does | Built on the Jetson |
|---|---|---|---|
| [`rover_bringup`](rover_bringup/) | launch, Python | `real_bringup.launch.py` and `sim_bringup.launch.py`: the whole stack in dependency order, with one navigation switch `nav:=gseg\|fdem\|zed`. Stage launches (localization, loop_closure, navigation, ground_navigation, mapping, zed_slam), AprilTag / ArUco, Foxglove bridge, start-up monitor and sensor gates, Nav2 configs | yes |
| [`rover_control`](rover_control/) | C++ | `swerve_drive_controller`, a ros2_control controller for the 4-wheel ±90° swerve (swerve / ackermann / spot / crab); twist_mux priorities; EKF configs | yes |
| [`rover_description`](rover_description/) | URDF | One description: `is_sim:=true` adds Gazebo control and sensors, `is_sim:=false` (default) is the CAN hardware, `use_mock_hardware:=true` runs the controllers with no CAN adapter | yes |
| [`rover_simulation`](rover_simulation/) | launch | Gazebo launch, ROS↔Gazebo bridges, shared sim models (AprilTags, ArUco poles, landmarks), sim-only helpers. Worlds live in the competition packages | **no** (`tools/build.sh jetson` skips it) |
| [`rover_exploration`](rover_exploration/) | Python | `apriltag_localizer.py` (arena frame from wall tags), `apriltag_overlay.py` (debug image), `frontier_explorer.py` | yes |
| [`rover_mission`](rover_mission/) | Python | General mission tools: `dense_map.py` (ZED-coloured 3-D map on the loop-closed path), `map_render.py`, `bt_viewer.py` (live behaviour-tree view on :8090) | yes |
| [`rover_terrain_layer`](rover_terrain_layer/) | C++ | Nav2 costmap layer from FastDEM's slope / step / roughness (`nav:=fdem`) | yes |
| [`rover_behaviors`](rover_behaviors/) | C++ | Nav2 recovery `CrabWalk`: slide sideways out of a lethal cell | yes |
| [`rover_interfaces`](rover_interfaces/) | msg | `Excavate` action (dig / dump / stow) | yes |
| [`steadywin_hardware`](steadywin_hardware/) | C++ | ros2_control `SystemInterface` for the Steadywin GIM motors over SocketCAN | yes |
| [`wheel_control_gui`](wheel_control_gui/) | Python | Operator GUI for the drivetrain (web, :8080), also usable standalone | yes |

## Conventions

- **Real rover is the default.** Every launch defaults to wall time and the real
  sensors; `sim_bringup` passes `use_sim_time:=true` and `sim:=true` to everything it
  starts. Launches that behave differently in simulation (`apriltag`, `aruco`,
  `foxglove`) take `sim:=true|false`.
- **One owner per TF edge**: FAST-LIO (or the EKF) `odom → base_footprint`,
  SC-PGO `map → odom`, the AprilTag localiser `arena → map`.
- **twist_mux is the only publisher of drivetrain commands**: Nav2 (10) <
  mission precision moves (20) < `/cmd_vel` scripts (50) < keyboard (90) <
  joystick (100) < GUI (110); `e_stop` locks everything.

Architecture and design notes: [docs/ARCHITECTURE.md](../../docs/ARCHITECTURE.md).
