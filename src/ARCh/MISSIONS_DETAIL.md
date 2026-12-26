# ARCh missions - detail

### 6b. Competition missions (`rover_mission`)

Two mission launch files, one per scored task. Both run on top of `sim_bringup`.

#### Site Preparation, Activity 4: exploratory mapping (rule 11.7)

```bash
ros2 launch arch_missions site_prep_mapping.launch.py       # you drive, the stack maps
ros2 run arch_missions map_report.py                        # after the run: slides material
```

- **You drive** — web GUI `http://localhost:8080` or teleop on `/cmd_vel_key`. Nav2 is
  **off** (`navigation:=true` to have it).
- **Start-area frame (rule 11.7.3):** `start_pose:="[x, y, yaw_deg]"` is where the rover
  stands, in the frame given at the task briefing, when you launch (measure it while setting
  up). A static TF `start_area → map` carries it; the cube detector reports in `start_area`,
  and the dense map and report are drawn in it. Default `[0, 0, 0]` = the rover's own start
  pose (in `arch_site_prep` that is the start-area centre, +x into the arena, as the ground truth).
- One run folder, `~/rover_maps/site_prep_<date_time>/` (`run_name:=` to choose):

  | file | from | what |
  |---|---|---|
  | `cubes.csv` | `cube_detector` (ZED 2i) | the four cubes in the start-area frame |
  | `dense_map.pcd`, `.json` | `dense_map` | **every** FAST-LIO point (`/cloud_registered_body`, full deskewed scan) at 2.5 cm, re-placed on the SC-PGO loop-closed path, coloured from the ZED 2i, plus ZED depth points within 3.5 m |
  | `map.pcd`, `trajectory.tum` | `map_saver_3d` | SC-PGO's own (coarse, 40 cm) map and the rover path |
  | `start_area.yaml` | the launch file | the start pose used |

  The dense map keeps scans in ≤ 1 m submaps and moves each submap with the loop-closure
  correction of its time, so drift corrections reach the old parts of the map. Each point's
  colour is the weighted mean over the camera frames that saw it (z-buffered; close,
  central views weigh more). Saved on Ctrl+C and every 120 s; `/dense_map` is a 10 cm live
  preview.
- `map_report.py [run] [--truth cubes.yaml] [--arena X0 X1 Y0 Y1]` writes `report/`:
  `1_orthophoto.png` (2.5 cm true colour), `2_elevation.png` (hill-shaded, 10 cm contours),
  `3_hazards.png`, `4_coverage.png` (density, holes), `5_3d_view.png`, `elevation.npz` and
  `summary.md`: frame, cube table, each product and its purpose (rule 11.7.7.2), and numbers
  for coverage (m², % of `--arena`), completeness (% of the footprint without holes),
  resolution (points/m², point spacing) and accuracy (surface thickness on flat ground,
  loop-closure corrections). `--truth` adds per-cube error and rule 11.7.4 points (sim:
  `src/ARCh/arch_missions/worlds/arch_site_prep_ground_truth.yaml`).
- `map_render.py [run] [--video] [--title ...]` adds presentation renders of the dense map
  (`render_hero.png`, `render_top.png`, `render_low.png`, and `render_orbit.mp4` with
  `--video`).
- `world:=erc_yard` maps the ERC Mars yard with the same pipeline (no cubes there).
- RViz layout `arch_missions/rviz/site_prep_mapping.rviz` (fixed frame `odom`).
- The rulebook places **no AprilTags** in the outdoor arena (only Task 12 has them, rule
  12.4.3); `arch_site_prep` has the lander and ramp, caches, rocks, rock-clearing area and cubes.

#### Task 12: Excavation & Autonomy, autonomous phase (rule 12.5)

```bash
ros2 launch arch_missions task12_autonomy.launch.py                   # live tree: http://localhost:8090
ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true   # arena frame from the wall tags
```

- **Mission behaviour tree** `behavior_trees/task12_mission.xml` (BehaviorTree.CPP, run by
  `mission_bt`), one subtree per scored activity, each **verified** on the rover footprint
  before its points are recorded:
  A1 leave the start square → A2 through the OZ into the RAZ → repeat {A3 dig, A4 dump in
  the BCZ} while time allows → stow. Navigation retries, an alternative dig site, and an
  activity that cannot be verified costs its points, not the mission.
- **FinalApproach** after Nav2 arrives at the dig / dump pose: spot turn to the exact heading,
  then straight along it to within 5 cm (twist_mux input `/cmd_vel_mission`, priority 20).
- **Zones and poses** in `config/task12_mission.yaml`, in arena coordinates — copy the
  organisers' schematic in on the day. With `apriltags:=true` the arena is located from the
  wall tags (`arena → map`); otherwise from the known start pose.
- **Excavation** is the action `rover_interfaces/action/Excavate` (DIG / DUMP / STOW, target
  volume, progress feedback). `excavation_server.py` is a **dummy** that only times it;
  serve the same action from your mechanism driver and launch with `excavation:=external`.
- **Live view** `http://localhost:8090`: the whole tree coloured by state (running / success /
  failure), the active branch unfolded, score card A1–A4, time left, cycles, deposited volume.
  Groot2 can also connect on port 1667. `/mission/status` carries the same as JSON.
- Starts by itself once Nav2 is active (`auto_start:=false` waits for
  `ros2 service call /mission/start std_srvs/srv/Trigger`) — rule 12.5.2 forbids touching
  the controls after the first movement.
- `arch_indoor` now has the designated BCZ, 2 m × 0.7 m, with red-and-white striped sticks
  (rule 12.10.2).

Measured in simulation: 3 dig/dump cycles, A1–A4 all verified (50/50 autonomy points),
7500 cm³ deposited in 273 s; with AprilTags the arena alignment was within 3 cm, and the
final approach put the rover 2–5 cm / < 1° from the dump pose.

---

## On the real rover

##### Competition missions (`rover_mission`)

The same two missions as in simulation, on top of `real_bringup`
(`nav:=gseg|fdem nav:=gseg`). Lidar terminal as usual first.

**Site Preparation, Activity 4 — exploratory mapping (rule 11.7).** You drive, the stack maps:

```bash
ros2 launch arch_missions site_prep_mapping.launch.py
ros2 run arch_missions map_report.py        # after the run: report/*.png + summary.md
```

- Nav2 **off** (`navigation:=true` to have it); drive from the web GUI
  `http://<jetson-ip>:8080` or teleop on `/cmd_vel_key`. Starts the ZED 2i.
- **Start-area frame (rule 11.7.3):** measure where the rover stands in the frame given at
  the task briefing and launch with `start_pose:="[x, y, yaw_deg]"`. A static TF
  `start_area → map` carries it; cubes, dense map and report are all in `start_area`.
- One run folder `~/rover_maps/site_prep_<date_time>/` (`run_name:=`; the normal per-run map
  saver is off, `map_saver:=false`): `cubes.csv`, `dense_map.pcd` (every FAST-LIO point at
  2.5 cm, re-placed on the SC-PGO loop-closed path, coloured from the ZED 2i, plus ZED depth
  points within 3.5 m), `map.pcd` + `trajectory.tum`, `start_area.yaml`. Saved on Ctrl+C and
  every 120 s; live 10 cm preview on `/dense_map`.
- The ZED runs with `zed2i_mapping.yaml` here (`zed_params:=`): full 1280×720, NEURAL depth,
  confidence filtering. Check the parameter names against the installed zed-ros2-wrapper
  version the first time.
- `map_report.py [run] [--arena X0 X1 Y0 Y1]` → orthophoto (2.5 cm), hill-shaded elevation,
  hazards, coverage/holes, 3-D view, `summary.md` with coverage, completeness, resolution and
  accuracy numbers (rule 11.7.7.3). RViz layout: `arch_missions/rviz/site_prep_mapping.rviz`.
- **For a good map on the day:** calibrate the ZED ↔ Mid-360 extrinsic (the URDF mount)
  before the event, or the colours land beside the geometry; drive at ≤ 0.3 m/s with pauses
  at features; lanes ~4–5 m apart so the camera sees all the ground; return to the start
  area at the end so ScanContext closes the loop; fix the ZED exposure on site if the light
  is steady.

**Task 12 — Excavation & Autonomy, autonomous phase (rule 12.5):**

```bash
ros2 launch arch_missions task12_autonomy.launch.py                   # live tree: http://<jetson-ip>:8090
ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true   # arena frame from the wall tags (starts the ZED)
```

- Behaviour tree `behavior_trees/task12_mission.xml`: A1 leave start → A2 through the OZ into
  the RAZ → repeat {A3 dig, A4 dump in the BCZ} while time allows → stow. Every activity is
  verified on the rover footprint before it scores; Groot2 can connect on port 1667,
  `/mission/status` has the same as JSON.
- **Zones and poses**: `config/task12_mission.yaml` (`mission_params:=`), arena coordinates —
  the defaults are the simulated arena; copy the organisers' schematic in on the day.
- **Excavation**: action `rover_interfaces/action/Excavate` (DIG / DUMP / STOW). The default
  `excavation:=dummy` only times it; serve the action from the mechanism driver and launch
  with `excavation:=external`.
- Starts once Nav2 is active (`auto_start:=false` waits for
  `ros2 service call /mission/start std_srvs/srv/Trigger`). Rule 12.5.2: nobody touches the
  controls after the first movement — set everything up before.
- Bench test without the drivetrain: `use_mock_hardware:=true`.

Tested in simulation (50/50 autonomy points, 3 cycles); not yet run on the rover.
