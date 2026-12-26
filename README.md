# Team Interplanetar — Rover Autonomy

**BUET Mars Rover Team.** One ROS 2 Jazzy codebase for the rover, in simulation
(Gazebo, on a laptop) and on the real rover (Jetson): a 4-wheel ±90° swerve drive,
Livox Mid-360 + FAST-LIO2 localisation, ScanContext loop closure, Nav2 on
ground segmentation, and the missions of each competition we enter.

| Competition | Folder | Status |
|---|---|---|
| **ARCh** — Australian Rover Challenge | [`src/ARCh/`](src/ARCh/) | Site Preparation mapping, Task 12 Excavation & Autonomy |
| **ERC** — European Rover Challenge | [`src/ERC/`](src/ERC/) | Mars-yard world; missions next |
| **ARC** | [`src/ARC/`](src/ARC/) | not started |

---

## Repository layout

```
src/
├── core/                        the rover, shared by every competition
│   ├── rover_bringup            sim_bringup / real_bringup, Nav2, localisation, Foxglove, AprilTag/ArUco
│   ├── rover_control            swerve_drive_controller (ros2_control), twist_mux, EKF config
│   ├── rover_description        URDF: one description for Gazebo and the hardware
│   ├── rover_simulation         Gazebo launch, bridges, shared sim models (NOT built on the Jetson)
│   ├── rover_exploration        AprilTag arena localiser, frontier explorer
│   ├── rover_mission            mission tools: dense colour map, behaviour-tree viewer, map renders
│   ├── rover_terrain_layer      Nav2 costmap layer from FastDEM (slope / step / roughness)
│   ├── rover_behaviors          Nav2 recovery: CrabWalk
│   ├── rover_interfaces         actions (Excavate)
│   ├── steadywin_hardware       ros2_control hardware interface for the GIM motors over CAN
│   └── wheel_control_gui        operator GUI for the drivetrain (real rover)
├── ARCh/arch_missions           ARCh missions, configs, behaviour tree, Gazebo worlds
├── ERC/erc_missions             ERC Gazebo world (add ERC packages next to it)
├── ARC/arc_missions             empty skeleton
└── third_party/                 FAST_LIO, SC-PGO, FastDEM, ground_seg (vendored, patched)
docs/                            install, simulation, real rover, architecture, competition rules
tools/                           build script, stop/cleanup scripts, Jetson setup, diagnostics
```

Each folder has its own README. Competition folders hold **packages**, so a
competition can grow several (e.g. `src/ERC/erc_missions`, `src/ERC/erc_probing`).

---

## Quick start

Full setup (dependencies, Livox driver, ZED, CAN): **[docs/INSTALL.md](docs/INSTALL.md)**.

```bash
git clone https://github.com/InterplanetarCodebase/interplanetar_rover_ws.git ~/rover_ws
cd ~/rover_ws
tools/build.sh            # laptop: everything, including the simulation
tools/build.sh jetson     # rover:  everything except Gazebo
source install/setup.bash # in every new terminal (after ~/ws_livox)
```

Always build through `tools/build.sh`: it sources `~/ws_livox` (and `~/ws_zed`)
first, and FAST-LIO cannot start if the workspace was built without them.

---

## Running

### The rover stack

```bash
ros2 launch rover_bringup sim_bringup.launch.py                    # simulation (Gazebo)
ros2 launch rover_bringup sim_bringup.launch.py world:=erc_yard    # any competition's world
ros2 launch rover_bringup real_bringup.launch.py                   # real rover (Jetson)
ros2 run rover_bringup rover_start                                 # real rover, interactive: checks sensors, picks the mode
```

**Navigation — one switch, three stacks** (`nav:=`, same on both bringups):

| `nav:=` | Localisation | Obstacles for Nav2 | Where |
|---|---|---|---|
| `gseg` *(default)* | FAST-LIO2 + ScanContext (SC-PGO) | GSeg3D ground segmentation → ground-consistency layer | sim + real |
| `fdem` | FAST-LIO2 + ScanContext (SC-PGO) | FastDEM elevation map → `rover_terrain_layer` | sim + real |
| `zed` | ZED 2i tracking + RTAB-Map | ZED depth → laser scan | real only |

Other switches: `navigation:=false` (map only, you drive), `loop_closure:=false`,
`aruco:=true` (tag following), `foxglove:=false`, `ekf:=true`, `rviz:=false`.
`--show-args` lists them all.

### Missions

```bash
ros2 launch arch_missions site_prep_mapping.launch.py     # ARCh Site Prep: you drive, it maps + cube picker
ros2 launch arch_missions task12_autonomy.launch.py       # ARCh Task 12: autonomous behaviour tree
```

Mission launches pick **simulation or the real rover by themselves**
(`sim:=auto`: simulation where `rover_simulation` is installed — the laptop —
real rover where it is not — the Jetson build). Force with `sim:=true|false`.
Details: [src/ARCh/README.md](src/ARCh/README.md).

### Watching it

| What | Where |
|---|---|
| Foxglove (replaces RViz on the rover) | `ws://<jetson-ip>:8765` (sim: `ws://localhost:8765`) + a layout from `*/foxglove/*.json` |
| Drive GUI | `http://<host>:8080` |
| Mission behaviour tree + score (Task 12) | `http://<host>:8090`, Groot2 on port 1667 |
| Cube picker (Site Prep) | `http://<host>:8082` |

Stop everything: `tools/kill_stack.sh`.

---

## Documentation

| | |
|---|---|
| [docs/INSTALL.md](docs/INSTALL.md) | dependencies, Livox / ZED drivers, CAN, laptop and Jetson setup |
| [docs/SIMULATION.md](docs/SIMULATION.md) | worlds, switches, saved maps, regenerating arenas |
| [docs/REAL_ROVER.md](docs/REAL_ROVER.md) | commissioning, running, Foxglove, tuning, troubleshooting |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | packages, TF tree, velocity chain, Nav2 design, known limitations |
| [docs/ARCh/](docs/ARCh/) | ARCh rules, task summaries, competition-day runbook, Task 12 mission logic (PDF), site map |
| [docs/ERC/](docs/ERC/) | ERC Mars-yard map |

## Adding a competition or mission

1. Make a package in the competition's folder, e.g. `src/ERC/erc_navigation/` (copy
   the layout of `src/ARCh/arch_missions`).
2. Gazebo worlds go in `<pkg>/worlds/` with an entry in `<pkg>/worlds/worlds.yaml`
   (name → spawn pose); `sim_bringup world:=<name>` then finds them. Add the
   package name to `COMPETITION_PACKAGES` in `rover_bringup/launch/sim_bringup.launch.py`
   if it is a new one.
3. Mission launch files include `sim_bringup` / `real_bringup` (see
   `arch_missions/launch/task12_autonomy.launch.py` for the `sim:=auto` pattern).
4. Keep anything that is not competition-specific in `src/core/`.

## Licence

MIT for our packages; third-party packages keep their own licences (see each
package in `src/third_party/`).
