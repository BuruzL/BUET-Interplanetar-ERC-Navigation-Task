# src/ARCh — Australian Rover Challenge (ARCh 2027)

Package: [`arch_missions`](arch_missions/)

| Task | Launch | What it does |
|---|---|---|
| **Site Preparation** — mapping (rule 11.7) | `site_prep_mapping.launch.py` | You drive; the stack maps (FAST-LIO2 + ScanContext), builds a ZED-coloured dense map, and you click cubes on the camera feed to anchor them. No Nav2. |
| **Task 12** — Excavation & Autonomy (rule 12.5) | `task12_autonomy.launch.py` | Autonomous behaviour tree on Nav2: leave start → through the obstacle zone → dig → dump in the berm zone, repeated while time allows. |

Both launches run **in simulation or on the real rover**: `sim:=auto` (default)
picks simulation where `rover_simulation` is installed (laptop) and the real
rover where it is not (Jetson build). Force with `sim:=true|false`.

## Site Preparation

```bash
ros2 launch arch_missions site_prep_mapping.launch.py
ros2 launch arch_missions site_prep_mapping.launch.py start_pose:="[1.0, 0.5, 90]"   # rover pose in the start-area frame
ros2 run arch_missions map_report.py                                               # afterwards: report/*.png + summary.md
```

| | |
|---|---|
| Drive | `http://<host>:8080` (or keyboard teleop on `/cmd_vel_key`) |
| Pick cubes | `http://<host>:8082`: click a cube on the ZED feed, press **R / G / B / W** |
| Watch | Foxglove `ws://<host>:8765`, layout `arch_missions/foxglove/ARCh_site_prep_layout.json` |
| Output | `~/rover_maps/site_prep_<date_time>/`: `cubes.csv`, `dense_map.pcd`, `map.pcd`, `trajectory.tum` |

Hold the rover **still for ~100 s** after FAST-LIO starts (gravity and heading
initialise; moving early tilts the map and every cube).

## Task 12

```bash
ros2 launch arch_missions task12_autonomy.launch.py                              # starts by itself
ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true auto_start:=false   # competition
ros2 service call /mission/start std_srvs/srv/Trigger                            # the hands-off moment
```

| | |
|---|---|
| Behaviour tree + score | `http://<host>:8090` (Groot2: port 1667) |
| Watch | Foxglove, layout `arch_missions/foxglove/ARCh_task12_layout.json` |
| Excavation | `excavation:=dummy` (default, times the dig/dump) or `external` (your mechanism driver serves the `excavate` action) |

## What to change on competition day

Only two files, filled in from the organisers' schematic (no code changes):

| File | Fields |
|---|---|
| [`config/arena_tags.yaml`](arch_missions/config/arena_tags.yaml) | tag family, ids, **measured** sizes (black border), and each tag's pose `[x, y, z, yaw_deg]` in the arena frame |
| [`config/task12_mission.yaml`](arch_missions/config/task12_mission.yaml) | zones (`zone.*`), goal poses (`pose.*`), `start_pose_in_arena`, cycles / timing |

Step-by-step: [docs/ARCh/COMPETITION_DAY.md](../../docs/ARCh/COMPETITION_DAY.md).
How the mission code works (PDF): [docs/ARCh/mission_logic/](../../docs/ARCh/mission_logic/).
More detail on both missions: [MISSIONS_DETAIL.md](MISSIONS_DETAIL.md).

## Package contents

```
arch_missions/
├── launch/          site_prep_mapping, task12_autonomy
├── config/          task12_mission.yaml (zones, poses), arena_tags.yaml (tag layout)
├── behavior_trees/  task12_mission.xml
├── src/             mission_bt.cpp - the Task 12 behaviour-tree executor and its nodes
├── scripts/         cube_detector.py, excavation_server.py (dummy), map_report.py,
│                    generate_arch_site_prep.py, generate_arch_indoor.py (world generators)
├── worlds/          arch_site_prep, arch_indoor (+ worlds.yaml: spawn poses)
├── models/          their meshes and textures
├── foxglove/        mission layouts
└── rviz/            site_prep_mapping.rviz
```

Regenerate a world after editing its generator, then rebuild:

```bash
python3 src/ARCh/arch_missions/scripts/generate_arch_site_prep.py   # also writes the cube ground truth
python3 src/ARCh/arch_missions/scripts/generate_arch_indoor.py      # also writes config/arena_tags.yaml
tools/build.sh full --packages-select arch_missions
```
