"""SIMULATED rover bringup: Gazebo plus the full autonomy stack.

Mirrors real_bringup.launch.py: same stages, same default stack, same
switches - only the drivetrain and the sensors are Gazebo instead of
CAN / Livox / ZED.

NAVIGATION: one switch
  1. PRIMARY (the default, so nav can be left out)
    ros2 launch rover_bringup sim_bringup.launch.py nav:=gseg
        # FAST-LIO2 + ScanContext / SC-PGO + GSeg3D ground segmentation + Nav2
  2. ZED 2i only: real rover only (real_bringup nav:=zed)
  3. FastDEM elevation map
    ros2 launch rover_bringup sim_bringup.launch.py nav:=fdem
        # FAST-LIO2 + ScanContext / SC-PGO + FastDEM + Nav2 rover_terrain_layer

DEFAULT STACK (nav:=gseg, ekf:=false)
-----------------------------------------------------
  1. simulation    Gazebo (world:=arch_site_prep | arch_indoor | erc_yard)
                   + controllers + twist_mux (+ cube detector in arch_site_prep) t=0
  2. localization  FAST-LIO2 (LOCAL)      -> odom -> base_footprint      t=30
                   odom_relay.py          /Odometry -> /odometry/local
  3. loop_closure  SC-PGO / ScanContext (GLOBAL) -> map -> odom          t=38
                   map_saver_3d.py        ~/rover_maps/sim_<time>/map.pcd
  4. navigation    GSeg3D ground segmentation -> body_mask -> Nav2 with the
                   ground consistency layer in both costmaps; global
                   planning in SC-PGO's map frame, local in odom         t=46

    ros2 launch rover_bringup sim_bringup.launch.py                       # ARCh site prep
    ros2 launch rover_bringup sim_bringup.launch.py world:=arch_indoor    # ARCh Task 12
    ros2 launch rover_bringup sim_bringup.launch.py world:=erc_yard       # ERC Mars yard

OTHER STACKS
------------
  nav:=fdem   FastDEM elevation map + rover_terrain_layer, all in
                            odom (mapping.launch.py at t=44, navigation at t=52)
  ekf:=true            robot_localization EKF (FAST-LIO pose + wheel odom +
                       IMU) owns odom -> base_footprint instead of FAST-LIO
  loop_closure:=false  no SC-PGO; an identity map -> odom keeps the ground
                       stack's map frame valid
  aruco:=true          tag tracking + following (aruco.launch.py, t=60)
  foxglove:=false      no Foxglove bridge (default on: ws://localhost:8765)

Each stage is delayed behind the previous one because each consumes the one
before it: FAST-LIO needs /clock and the sensor bridge, SC-PGO needs
FAST-LIO's /Odometry, and Nav2's layers need the segmented clouds (or
FastDEM's feature layers). The delays are startup staggering, not
synchronisation -- every node still tolerates its input arriving late.

MAPPING AND LOCALISATION ONLY, DRIVEN BY HAND
---------------------------------------------
    ros2 launch rover_bringup sim_bringup.launch.py navigation:=false

Keeps Gazebo, FAST-LIO, SC-PGO, RViz and the twist_mux chain; leaves out
segmentation, the planner, the controller and both costmaps. Then drive it
from a second terminal:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard \\
        --ros-args -r /cmd_vel:=/cmd_vel_key

/cmd_vel_key, not /cmd_vel: the keyboard is a twist_mux input at priority 90.
twist_mux is the FINAL arbiter and the sole publisher of /cmd_vel - Nav2 is
just one of its inputs, so removing Nav2 removes an input and leaves the rest
of the chain intact.
"""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetLaunchConfiguration, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


# Gazebo worlds live in the COMPETITION packages (src/ARCh, src/ARC, src/ERC),
# each listing its own in worlds/worlds.yaml (name -> spawn pose). world:=<name>
# is looked up in all of them, so adding a competition world needs no change here.
COMPETITION_PACKAGES = ['arch_missions', 'arc_missions', 'erc_missions']


def find_worlds():
    """{name: (share_dir, spawn (x, y, z, yaw), description)} over all competitions."""
    worlds = {}
    for pkg in COMPETITION_PACKAGES:
        try:
            share = get_package_share_directory(pkg)
        except Exception:  # noqa: BLE001 - package not built: it has no worlds
            continue
        table = os.path.join(share, 'worlds', 'worlds.yaml')
        if not os.path.isfile(table):
            continue
        with open(table) as f:
            for name, w in (yaml.safe_load(f) or {}).items():
                worlds[name] = (share, [str(v) for v in w['spawn']], w.get('description', ''))
    return worlds


def _simulation(context):
    if LaunchConfiguration('simulation').perform(context) != 'true':
        return []
    world = LaunchConfiguration('world').perform(context)
    share, spawn_default, _ = find_worlds()[world]
    # model:// URIs of every competition's worlds and models (the package hooks
    # do the same, but only in shells opened after a build)
    paths = [os.path.join(sh, d) for sh, _, _ in find_worlds().values() for d in ('models', 'worlds')]
    os.environ['GZ_SIM_RESOURCE_PATH'] = ':'.join(
        dict.fromkeys(paths + [p for p in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(':') if p]))
    sim_share = get_package_share_directory('rover_simulation')
    spawn = {}
    for k, default in zip(('spawn_x', 'spawn_y', 'spawn_z', 'spawn_yaw'), spawn_default):
        spawn[k] = LaunchConfiguration(k).perform(context) or default
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'world_file': os.path.join(share, 'worlds', world + '.sdf'),
            'gz_gui': LaunchConfiguration('gz_gui'),
            'sim_camera_fov': LaunchConfiguration('sim_camera_fov'),
            'ekf': LaunchConfiguration('ekf'),
            **spawn,
        }.items())]


def generate_launch_description():
    bringup_share = get_package_share_directory('rover_bringup')
    worlds = find_worlds()

    use_sim_time = LaunchConfiguration('use_sim_time')

    # RViz layout per stack: ground_navigation.rviz (fixed frame map:
    # segmented ground / obstacle points, both costmaps, SC-PGO map, tag
    # target) or terrain_verification.rviz (fixed frame odom: raw elevation,
    # the three FastDEM feature layers and the resulting costmaps).
    rviz_cfg = PythonExpression([
        "'", os.path.join(bringup_share, 'rviz', ''), "' + ('ground_navigation.rviz' if '",
        LaunchConfiguration('nav_stack'), "' == 'ground' else 'terrain_verification.rviz')"])

    def when(expr):
        """IfCondition on a python expression over launch arguments."""
        return IfCondition(PythonExpression(expr))

    nav_stack = LaunchConfiguration('nav_stack')
    ground = ["'", nav_stack, "' == 'ground'"]
    terrain = ["'", nav_stack, "' == 'terrain'"]

    def stage(name, extra=None):
        args = {'use_sim_time': use_sim_time}
        if extra:
            args.update(extra)
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(bringup_share, 'launch', name)]),
            launch_arguments=args.items())

    return LaunchDescription([
        # ---- navigation stack: the ONE mode switch (as on the real rover;
        # zed is real-rover only - the simulated ZED has no tracking) ----
        DeclareLaunchArgument(
            'nav', default_value='gseg',
            choices=['gseg', 'fdem'],
            description='gseg (primary): FAST-LIO2 + ScanContext (SC-PGO) + GSeg3D '
                        'ground segmentation + Nav2 (nav2_params_ground.yaml). fdem: '
                        'FAST-LIO2 + ScanContext + FastDEM + Nav2 (nav2_params_terrain.yaml).'),
        SetLaunchConfiguration('nav_stack', PythonExpression(
            ["'terrain' if '", LaunchConfiguration('nav'), "' == 'fdem' else 'ground'"])),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use /clock. Set false on the real rover.'),

        # ---- stage switches -------------------------------------------------
        DeclareLaunchArgument(
            'simulation', default_value='true',
            description='Launch Gazebo. Set false on the real rover, where the '
                        'Livox driver and base controllers come up separately.'),
        DeclareLaunchArgument(
            'loop_closure', default_value='true',
            description='Run SC-PGO for map->odom. Optional everywhere: the '
                        'rest of the stack lives in the odom frame. Adds '
                        'loop-closure correction and a consistent map frame.'),
        DeclareLaunchArgument('external_map_odom', default_value='false',
            description='External absolute localization owns map -> odom. Disable loop_closure too.'),
        DeclareLaunchArgument(
            'ekf', default_value='false',
            description='false (default, as on the real rover): FAST-LIO publishes '
                        'odom -> base_footprint and odom_relay.py republishes '
                        '/Odometry as /odometry/local. true: robot_localization EKF '
                        '(FAST-LIO + wheel odometry + IMU) owns the TF.'),
        DeclareLaunchArgument(
            'aruco', default_value='false',
            description='Tag tracking + following (aruco.launch.py, AprilTag 36h11 '
                        'id 4 - the crater arena has tags 0-7).'),
        DeclareLaunchArgument(
            'aruco_follow', default_value='true',
            description='aruco:=true - follow the tag from the start (false: '
                        'track only, enable with /aruco_follower/enable).'),
        DeclareLaunchArgument(
            'map_saver', default_value='true',
            description='Save this run\'s 3-D map to ~/rover_maps/sim_<time>/ '
                        '(on Ctrl+C and every 60 s).'),
        DeclareLaunchArgument(
            'navigation', default_value='true',
            description='Nav2 planning servers. navigation:=false gives the '
                        'mapping-and-localisation mode.'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'web_gui', default_value='true',
            description='Browser control GUI for the simulated rover on '
                        'http://localhost:<gui_port>. Drives through '
                        '/cmd_vel_key, so it overrides nav2 at the mux.'),
        DeclareLaunchArgument('gui_port', default_value='8080'),
        DeclareLaunchArgument(
            'foxglove', default_value='true',
            description='foxglove_bridge on ws://localhost:8765 (layout: '
                        'rover_bringup/foxglove/sim_mapping_layout.json).'),

        # ---- simulation options ---------------------------------------------
        DeclareLaunchArgument(
            'config_file', default_value='mid360_sim.yaml',
            description='FAST-LIO config: mid360_sim.yaml or mid360.yaml.'),
        DeclareLaunchArgument('sim_camera_fov', default_value='1.9199'),
        DeclareLaunchArgument(
            'gz_gui', default_value='true',
            description='Gazebo GUI. Costs HALF the lidar rate: gz renders all '
                        'sensors on one thread, and with the GUI up the '
                        'gpu_lidar achieved 5 Hz of its configured 10 Hz, which '
                        'starves FAST-LIO into IMU-only dead reckoning between '
                        'scans. RViz is nearly free - use that to watch.'),
        # ---- world ------------------------------------------------------------
        DeclareLaunchArgument(
            'world', default_value='arch_site_prep', choices=sorted(worlds),
            description='Any world of a competition package (worlds/worlds.yaml): ' +
                        '; '.join(f'{n} ({worlds[n][0].rstrip("/").split("/")[-1]}): '
                                  f'{worlds[n][2]}' for n in sorted(worlds))),
        # Empty = the world's own start pose (worlds.yaml). The rover must start
        # RESTING (FAST-LIO initialises gravity from the first IMU samples), so
        # z is terrain height + ~1-2 cm. ARCh Activity 1 (down the lander
        # ramp): world:=arch_site_prep spawn_x:=-2.20 spawn_z:=0.620
        DeclareLaunchArgument('spawn_x', default_value=''),
        DeclareLaunchArgument('spawn_y', default_value=''),
        DeclareLaunchArgument('spawn_z', default_value=''),
        DeclareLaunchArgument('spawn_yaw', default_value=''),

        # 1. Simulation (sim only): Gazebo + controllers + twist_mux.
        OpaqueFunction(function=_simulation),

        # 2. Localisation. The delay is deliberate and generous: FAST-LIO
        #    estimates gravity by averaging the first ~20 IMU samples, which
        #    assumes the robot is STATIONARY. The rover settles ~5 cm onto the
        #    terrain after spawning, and at a real-time factor near 0.13 that
        #    settle takes several seconds of wall time. Starting FAST-LIO during
        #    it derived gravity from a moving robot and permanently tilted the
        #    odom frame (observed: roll 22.4 deg / pitch -11.3 deg on a rover
        #    that was demonstrably level).
        TimerAction(period=30.0, actions=[
            stage('localization.launch.py',
                  {'config_file': LaunchConfiguration('config_file'),
                   # cloud_downsample.py only feeds FastDEM (nav:=fdem)
                   'downsample': PythonExpression(
                       ["'true' if '", nav_stack, "' == 'terrain' else 'false'"]),
                   # FAST-LIO owns odom -> base_footprint unless the EKF does
                   'publish_tf': PythonExpression(
                       ["'false' if '", LaunchConfiguration('ekf'), "' == 'true' else 'true'"])}),
            # ekf:=false: Nav2 keeps reading /odometry/local
            Node(package='rover_bringup', executable='odom_relay.py', name='odom_relay',
                 parameters=[{'input': '/Odometry', 'output': '/odometry/local',
                              'use_sim_time': use_sim_time}],
                 condition=UnlessCondition(LaunchConfiguration('ekf')),
                 output='screen'),
        ]),

        # 3. Loop closure: SC-PGO / ScanContext publishes map -> odom (global
        #    localisation). Consumes FAST-LIO's /Odometry, so it follows it.
        TimerAction(period=38.0, actions=[
            stage('loop_closure.launch.py')],
            condition=IfCondition(LaunchConfiguration('loop_closure'))),
        # Without SC-PGO nothing publishes map -> odom; the ground stack plans
        # in map, so hold it at identity (planning then happens in odom
        # coordinates). With apriltag.launch.py use world_frame:=map then.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_odom_identity',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[{'use_sim_time': use_sim_time}],
             condition=when(["'", LaunchConfiguration('loop_closure'), "' == 'false' and '",
                             LaunchConfiguration('external_map_odom'), "' == 'false' and "] + ground),
             output='screen'),

        # This run's 3-D map -> ~/rover_maps/sim_<date_time>/map.pcd (+ trajectory),
        # saved on Ctrl+C and every 60 s: SC-PGO's loop-closed map, or FAST-LIO's
        # scans accumulated when loop closure is off.
        TimerAction(period=40.0, actions=[
            Node(package='rover_bringup', executable='map_saver_3d.py', name='map_saver_3d',
                 parameters=[{'map_topic': '/aft_pgo_map', 'path_topic': '/aft_pgo_path',
                              'mode': 'latest', 'out_dir': '~/rover_maps/sim',
                              'use_sim_time': use_sim_time}],
                 condition=when(["'", LaunchConfiguration('map_saver'), "' == 'true' and '",
                                 LaunchConfiguration('loop_closure'), "' == 'true'"]),
                 output='screen'),
            Node(package='rover_bringup', executable='map_saver_3d.py', name='map_saver_3d',
                 parameters=[{'map_topic': '/cloud_registered', 'path_topic': '/path',
                              'mode': 'accumulate', 'voxel': 0.10, 'out_dir': '~/rover_maps/sim',
                              'use_sim_time': use_sim_time}],
                 condition=when(["'", LaunchConfiguration('map_saver'), "' == 'true' and '",
                                 LaunchConfiguration('loop_closure'), "' == 'false'"]),
                 output='screen'),
        ]),

        # 4a. nav:=gseg (default): GSeg3D ground segmentation + Nav2 on
        #     the ground consistency layer. No FastDEM.
        TimerAction(period=46.0, actions=[stage('ground_navigation.launch.py')],
                    condition=when(["'", LaunchConfiguration('navigation'), "' == 'true' and "]
                                   + ground)),

        # 4b. nav:=fdem: FastDEM (LOCAL mode, odom only), then Nav2 on
        #     its feature layers.
        TimerAction(period=44.0, actions=[stage('mapping.launch.py')],
                    condition=when(terrain)),
        TimerAction(period=52.0, actions=[stage('navigation.launch.py', {
            'params_file': os.path.join(bringup_share, 'config', 'nav2_params_terrain.yaml')})],
                    condition=when(["'", LaunchConfiguration('navigation'), "' == 'true' and "]
                                   + terrain)),

        # 5. Tag tracking / following, once Nav2 is up.
        TimerAction(period=60.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(bringup_share, 'launch', 'aruco.launch.py')]),
            launch_arguments={'sim': 'true', 'use_sim_time': use_sim_time,
                              'follow': LaunchConfiguration('aruco_follow')}.items())],
            condition=IfCondition(LaunchConfiguration('aruco'))),

        # The GUI is independent of the autonomy stages: it talks to
        # twist_mux and the controllers, so it is useful even when nav2 is off.
        TimerAction(period=20.0, actions=[
            Node(package='rover_bringup', executable='sim_web_gui.py',
                 name='sim_web_gui',
                 parameters=[{'use_sim_time': use_sim_time,
                              'port': LaunchConfiguration('gui_port')}],
                 output='screen')],
            condition=IfCondition(LaunchConfiguration('web_gui'))),

        # Foxglove bridge, as real_bringup does (foxglove.launch.py)
        TimerAction(period=4.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(bringup_share, 'launch', 'foxglove.launch.py')]),
            launch_arguments={'sim': 'true', 'use_sim_time': use_sim_time}.items())],
            condition=IfCondition(LaunchConfiguration('foxglove'))),

        # RViz is owned HERE, not by navigation.launch.py, so that it comes up
        # in every mode, including navigation:=false.
        TimerAction(period=46.0, actions=[
            Node(package='rviz2', executable='rviz2',
                 arguments=['-d', rviz_cfg],
                 parameters=[{'use_sim_time': use_sim_time}],
                 output='screen')],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
