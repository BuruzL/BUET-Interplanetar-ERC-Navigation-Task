# tools

| Script | What it does |
|---|---|
| `build.sh [full\|jetson] [colcon args]` | Build the workspace. `full` (laptop): everything. `jetson` (rover): everything except the Gazebo simulation. Sources ROS and the Livox/ZED driver workspaces first - always build through it. |
| `kill_stack.sh` | Stop every process of this stack (launches, Gazebo, drivers, Nav2, RViz) cleanly, then forcefully. |
| `clean_dds_shm.sh` | Remove stale DDS shared-memory files left by killed processes (fixes Nav2 lifecycle hangs). |
| `jetson_root_setup.sh` | One-time root setup on the Jetson: apt packages, `rosdep init`, Livox-SDK2 install, and permission for `ip` to raise the CAN link without root. `sudo bash tools/jetson_root_setup.sh` |
| `network/dds_wifi_guard.sh` | Stops a slow Wi-Fi viewer from stalling the rover's DDS publishers (bigger socket buffers, capped Wi-Fi queues). `sudo tools/network/dds_wifi_guard.sh --install` |
| `patches/zed-ros2-wrapper_base_frame.patch` | Patch for zed-ros2-wrapper (`nav:=zed`: ZED odometry published as `odom → base_footprint`). |
| `record_nav_debug.sh` | Record the topics needed to debug Nav2 / tag following (MCAP, open in Foxglove). |
| `test_apriltag_math.py` | Offline check of the AprilTag localiser's frame maths. |
| `guide/` | Generator of the old real-rover workspace guide PDF (`docs/archive/real_rover_workspace_guide_2026-10.pdf`, pre-merge). |

## Diagnostics (run with the workspace sourced and the stack up)

| Script | Answers |
|---|---|
| `nav_test.py` | Does Nav2 plan and drive a goal, and how far does localisation drift versus Gazebo ground truth? |
| `terrain_thresholds.py` | What fraction of cells each of slope/step/roughness marks lethal - i.e. which feature is driving the costmap. |
| `terrain_quality.py` | Elevation noise and the height-step distribution, for deciding whether a slope threshold is above the noise floor. |
| `lio_observability.py` | Point-to-plane translation observability of the current scan; a high condition number means lateral drift is expected. |

```bash
source install/setup.bash
python3 tools/nav_test.py
```
