# ERC 2026 — Navigation Traverse

Implementation for the supplied task sheet and repository snapshot
`bd4191a42f7763315f35c54f0165ac32ab3c5249`. Target: ROS 2 Jazzy + Gazebo
Harmonic. The navigation stack remains the repository's FAST-LIO2 + IMU,
GSeg3D and Nav2. No node responsible for motion reads ground truth. The
original ARCh and ordinary simulated bringups retain their previous defaults.

## 1. Install and build

In the repository root (after applying the overlay), follow `docs/INSTALL.md`
for the complete simulation stack. For these ERC scripts additionally install:

```bash
sudo apt install python3-numpy python3-scipy python3-matplotlib python3-pil python3-yaml python3-opencv \
  ros-jazzy-cv-bridge ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager \
  ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-default-plugins
source /opt/ros/jazzy/setup.bash
# Fresh workspace (build all dependencies):
bash tools/build.sh full
# If the workspace was already successfully built:
# bash tools/build.sh full --packages-select rover_description rover_simulation rover_bringup erc_missions
source install/setup.bash
```

The checked-in configs were generated from the supplied mesh and SDF. To regenerate
after changing geometry, in the workspace root:

```bash
ERC=src/ERC/erc_missions
python3 "$ERC/scripts/make_erc_collision.py"
python3 "$ERC/scripts/mesh_to_polygon.py" --margin 0.8
python3 "$ERC/scripts/generate_keepout_mask.py"
python3 "$ERC/scripts/nav_config.py"
python3 "$ERC/scripts/extract_landmarks.py"
python3 "$ERC/test/test_offline.py"
bash tools/build.sh full --packages-select erc_missions
```

**Mesh discrepancy resolved:** the original collision generator used the
bounding box of the scan plus a 3 m extension and filled *all* cells, including
the exterior notches. Its outline was a rectangle, contrary to the task.
The modified generator rasterizes the original scanned triangles at 5 cm,
fills internal scan holes, retains the largest connected region, and clips
the existing 25 cm collision surface to complete cells in that region. The
visual scan and pole assets are unchanged. This leaves the real irregular
outline (within the collision-grid accuracy); a Gazebo safety floor remains.
`mesh_to_polygon.py` then traces open OBJ boundary edges, welds duplicate
vertices, and composes the SDF include/model/link/collision pose and mesh scale.
It erodes conservatively by 0.8 m with a 5 cm raster allowance; an offline
test confirms every safety-boundary vertex has at least 0.8 m clearance.

## 2. Mandatory map/world preflight

Do this before a full run. Default spawn is (0, 0, 0.007) and yaw 0.
The camera must see markers: it performs a slow autonomous scan only after
odometry is available. The mission is disabled for the preflight.

```bash
ros2 launch erc_missions erc_navigation.launch.py mission_enabled:=false record:=false
# Other terminal after marker initialization:
ros2 topic echo /erc/start_pose --once --qos-durability transient_local
ros2 topic echo /ground_truth/odom --once
ros2 run tf2_ros tf2_echo map base_footprint
ros2 run tf2_ros tf2_echo map odom
```

Check estimated x/y against the known spawn and simulated true position and
heading. Ground truth is **only for this check** and recording. Check RViz
shows the main/safety polygons and keepout mask over the correct physical yard;
both polygon topics are published by the localizer even in mission-disabled mode. The current bag report calculates
the initial position error when truth samples bracket the startup timestamp.

The localizer consumes restamped ZED image/camera calibration and the
timestamped odom-to-camera transform. It decodes the existing 4x4 marker
patterns from texture data, uses the actual black rectangle dimensions and
offset within each panel, solves planar PnP, and tests the four possible
physical faces per pole. Multiple independent observations must resolve
the symmetric face ambiguity; clear position/orientation outliers are
rejected. Local FAST-LIO/IMU odometry propagates between sightings. The
localizer is the sole publisher of map -> odom; it publishes map-frame
`/odometry/filtered`. Nothing receives the launch spawn coordinates except
Gazebo. The ERC launch defaults to a 60-degree horizontal camera FOV rather
than the ordinary 110 degrees so small markers occupy more pixels without
increasing camera resolution. Set `camera_fov:=1.9199` to test the original optics.

Verify that the camera images show the expected texture orientation. The
model face UV orientation, exact recognition range, image transport timing,
and marker PnP behavior **require Gazebo validation**. If startup fails, do not
inject a guessed map pose. Check:

```bash
ros2 topic hz /sim/zed2i/optical/image_rect
ros2 topic info /sim/zed2i/optical/camera_info
ros2 run tf2_ros tf2_echo odom zed2i_left_camera_frame_optical
ros2 topic echo /erc/localized --once --qos-durability transient_local
```

A world region from which only one symmetrically marked pole is observable
may be ambiguous. Start in a region with two poles visible over the scan;
if the five-start test reveals blind regions, improve marker observation
coverage (camera optics or competition-approved pole layout) rather than
silently using ground truth or spawn coordinates.

## 3. Full autonomous mission

```bash
bash tools/kill_stack.sh
bash tools/clean_dds_shm.sh
source install/setup.bash
ros2 launch erc_missions erc_navigation.launch.py bag:=erc_run_01
```

Wait for FAST-LIO, camera localization and both costmaps. No manual goals or
teleoperation during the run. The mission sends WP1–WP4 one at a time, then
the localized start pose. It checks the safety polygon before each goal,
logs clamped goals, uses Nav2 recovery goals if the estimated rover center
enters the safety band, resumes the active waypoint, retries timed-out
waypoints and reports skips. The total simulation-time budget includes
startup scanning. The filter is enabled on both costmaps; the safety band
is high but non-lethal, outside is lethal, and the interior is free barring
obstacles sensed by GSeg3D. The global costmap does not contain a static layer.
The mission node exits on completion (or terminal timeout), which shuts
down the launch and finalizes the bag.

Monitor from another terminal:

```bash
ros2 topic echo /erc/mission_events
ros2 topic echo /erc/keepout_filter_info --once --qos-durability transient_local
ros2 topic echo /erc/keepout_mask --once --qos-durability transient_local --field info
ros2 lifecycle get /bt_navigator
ros2 param get /global_costmap/global_costmap filters
ros2 param get /local_costmap/local_costmap filters
```

The fence is a Nav2 costmap filter and recovery goals, not a stop polygon or
motion-command interception. Keepout remains active during recovery.

## 4. Report, no running simulator needed

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 src/ERC/erc_missions/scripts/plot_routes.py erc_run_01
```

Output: `erc_run_01_routes.pdf` and `erc_run_01_routes.json`. Recordings
contain `/plan`, `/odometry/filtered`, `/ground_truth/odom` and mission
events/start pose. The first matching plan of every action leg/attempt is
selected using the event's start/end time and target (not by guessing which
plan belongs to which waypoint). The table aggregates retries and recovery
attempts per waypoint. Distance to original waypoint on arrival is measured
from truth and estimate separately; driven length is estimated trajectory;
max gap is the symmetric point-to-polyline maximum distance. Missing data
is reported as a dash rather than zero. The route plot uses equal x/y scale.

`examples/SYNTHETIC_route_report.pdf` demonstrates format and tests report
logic with deterministic fabricated data, **not** an actual Gazebo result.
Replace it with the report from a successful real simulation recording before
submitting the task.

## 5. Acceptance matrix — run on the ROS/Gazebo machine

| Task | Procedure / acceptance evidence |
|---|---|
| Frame | Preflight at known spawn. Initial estimated x/y and heading match true frame; the report's initial error is small. |
| 1 | RViz both outlines/keepout aligned to mesh notches; compare visible obstacle points and no static layer. |
| 1 | Run the notch test below: first two goals cross the concave corner; OFF_YARD is clamped. Inspect first plans and route. |
| 1 | Mid-run perturb the simulated rover into the high-cost band (with a nearby marker sightline). Confirm RECOVERY event then resumption; do not publish velocity or manual goals. Test only: Gazebo set_pose is allowed as a perturbation, never as localization input. A large teleport may require marker reacquisition and FAST-LIO recovery; do not claim this test passed until observed. |
| 1 | 10 separate seeded random goal runs; true center never outside main polygon. Report every run, including failures. |
| 2 | Five separate runs from different valid spawn poses; >=4/5 reach each WP and return within 0.5 m, RMS <=0.3 m, total <1200 s. |
| 2 | Repeat one matched run with `marker_correction:=false`; initial ArUco alignment still runs, then corrections freeze. Compare localization RMS. |
| 3 | Real bag outputs plot/table with all five legs and first plans; no manual editing. |

Notch/clamping test (original competition waypoints unchanged):

```bash
ERC="$(pwd)/src/ERC/erc_missions"
ros2 launch erc_missions erc_navigation.launch.py waypoints_file:="$ERC/config/notch_test.yaml" bag:=erc_notch
python3 "$ERC/scripts/plot_routes.py" erc_notch --waypoints-file "$ERC/config/notch_test.yaml"
```

Random test (repeat seed 1 through 10, cleaning stack between runs):

```bash
ERC="$(pwd)/src/ERC/erc_missions"
SEED=1
python3 "$ERC/scripts/generate_test_goals.py" --seed "$SEED" --output "$(pwd)/random_${SEED}.yaml"
ros2 launch erc_missions erc_navigation.launch.py waypoints_file:="$(pwd)/random_${SEED}.yaml" bag:=erc_random_${SEED}
python3 "$ERC/scripts/plot_routes.py" erc_random_${SEED} --waypoints-file "random_${SEED}.yaml"
# After all 10:
python3 "$ERC/scripts/check_runs.py" --mode boundary erc_random_*_routes.json
```

Suggested distinct starts, selected from within the safety polygon. Z values
are approximate from nearby collision heights and must be checked for resting
wheel contact; adjust for terrain and wheel offset before each run.

| ID | x | y | approximate z | yaw |
|---|---:|---:|---:|---:|
| 1 | 0 | 0 | 0.007 (repository default) | 0 |
| 2 | 9 | 0 | -0.063 | 1.0 |
| 3 | 10 | 10 | 0.227 | -1.0 |
| 4 | 7 | 24 | 0.547 | 2.0 |
| 5 | -3 | 15 | 0.687 | -2.0 |

Example:

```bash
ros2 launch erc_missions erc_navigation.launch.py spawn_x:=9 spawn_y:=0 spawn_z:=-0.063 spawn_yaw:=1.0 bag:=erc_start_02
python3 src/ERC/erc_missions/scripts/plot_routes.py erc_start_02
# After all 5:
python3 src/ERC/erc_missions/scripts/check_runs.py --mode traverse erc_start_*_routes.json
# Repeat matched initial spawn with correction off:
ros2 launch erc_missions erc_navigation.launch.py marker_correction:=false bag:=erc_correction_off
python3 src/ERC/erc_missions/scripts/plot_routes.py erc_correction_off
python3 src/ERC/erc_missions/scripts/check_runs.py --mode comparison erc_run_01_routes.json erc_correction_off_routes.json
```

## Validation status

Eight offline tests pass: actual mesh irregularity and >=0.8 m clearance,
transform scale/rotation mathematics, waypoint clipping, mask values,
landmark code and face geometry, synthetic localization transform and
consensus, configuration, and synthetic route metrics/PDF. Python source
compiles. ROS 2/Gazebo were not installed in the editing environment; there
has been no colcon build, live marker detection, keepout path trial, teleport
trial, or successful ROS bag. All runtime criteria remain open. The changes
should be applied to a branch and tested in the real simulator before
merging or declaring the ERC tasks complete.
