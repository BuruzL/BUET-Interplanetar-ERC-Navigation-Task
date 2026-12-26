# src/ERC — European Rover Challenge

The next target. This folder holds **packages**; add ERC packages next to
`erc_missions` as they are needed (e.g. `erc_navigation`, `erc_probing`).

| Package | Contents |
|---|---|
| [`erc_missions`](erc_missions/) | The ERC Mars-yard Gazebo world (`erc_yard`: ArUco poles, landmarks, terrain mesh) |

```bash
ros2 launch rover_bringup sim_bringup.launch.py world:=erc_yard              # full stack in the Mars yard
ros2 launch rover_bringup sim_bringup.launch.py world:=erc_yard nav:=fdem    # with the FastDEM terrain stack
```

## Adding an ERC mission

Follow the ARCh package ([`src/ARCh/arch_missions`](../ARCh/arch_missions/)):

1. **Package**: `ros2 pkg create --build-type ament_cmake erc_<name>` inside `src/ERC/`
   (or add to `erc_missions`). Install `launch/`, `config/` and any scripts in its
   `CMakeLists.txt`.
2. **Launch file**: include `rover_bringup/sim_bringup.launch.py` or
   `real_bringup.launch.py` and add the mission nodes. Copy the `is_sim()` helper
   and the `sim:=auto` argument from `arch_missions/launch/task12_autonomy.launch.py`,
   so one launch file runs on the laptop and on the Jetson.
3. **Worlds**: put `<name>.sdf` in `<pkg>/worlds/`, models in `<pkg>/models/`, list
   the world in `<pkg>/worlds/worlds.yaml` (spawn pose), and install the
   `GZ_SIM_RESOURCE_PATH` hook as `erc_missions/CMakeLists.txt` does. A new package
   with worlds must also be added to `COMPETITION_PACKAGES` in
   `src/core/rover_bringup/launch/sim_bringup.launch.py`.
4. **Behaviour tree** (if autonomous): the Task 12 executor
   (`arch_missions/src/mission_bt.cpp`) is a working template - BehaviorTree.CPP v4,
   Nav2 goals, zone checks, live view on `/mission/bt_status` for `rover_mission/bt_viewer.py`.
5. Anything not ERC-specific (a new sensor driver, a navigation feature) goes to `src/core/`.

`scripts/make_erc_collision.py` regenerates the yard's collision mesh from its visual mesh.
