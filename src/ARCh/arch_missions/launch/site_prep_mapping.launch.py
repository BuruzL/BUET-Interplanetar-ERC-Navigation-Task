"""ARCh SITE PREPARATION - MAPPING ONLY (rule 11.7). Sim and real rover.
You drive the rover by hand; the stack only maps. Nav2 is never started.

RUN    (sim:=auto, the default: simulation where rover_simulation is installed -
        the laptop - and the real rover where it is not - the Jetson build)
    ros2 launch arch_missions site_prep_mapping.launch.py
    ros2 launch arch_missions site_prep_mapping.launch.py start_pose:="[1.0, 0.5, 90]"
    ros2 launch arch_missions site_prep_mapping.launch.py world:=erc_yard      # sim: another world

DRIVE    web GUI http://<host>:8080  (or keyboard teleop on /cmd_vel_key)
CUBES    http://<host>:8082 - click a cube on the ZED feed, press R / G / B / W
VIEW     Foxglove ws://<host>:8765, layout ARCh/arch_missions/foxglove/ARCh_site_prep_layout.json
AFTER    ros2 run arch_missions map_report.py      # newest run -> report/*.png, summary.md

WHAT RUNS
  sim_bringup / real_bringup (navigation:=false)  FAST-LIO2 + ScanContext (SC-PGO),
                  ZED 2i (real: zed2i_mapping.yaml), drive GUI, Foxglove
  cube_detector   manual cube picker, anchored in start_area      -> cubes.csv
  dense_map       every lidar point on the loop-closed path, 2.5 cm, ZED colour
                  + ZED depth near the rover                       -> dense_map.pcd
  map_saver_3d    SC-PGO loop-closed map + path                    -> map.pcd, trajectory.tum
  all into ONE run folder ~/rover_maps/site_prep_<date_time>/ (saved on Ctrl+C and every 60 s)

FRAMES  rule 11.7.3 wants the cubes "relative to the rover's starting area",
defined at the task briefing. start_pose:="[x, y, yaw_deg]" is where the rover
stands in THAT frame when the stack starts (measure it while setting up); a
static TF start_area -> map carries it. Default [0, 0, 0]: start_area = the
rover's own start pose.

HOLD STILL for ~100 s after FAST-LIO starts (sim: t = 30 s): it initialises
gravity and heading, and moving early tilts the whole map (and every cube) by ~1 deg.
"""
import math
import os
import time

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def is_sim(context):
    """sim:=auto -> simulation where rover_simulation is installed (not on the Jetson)."""
    want = LaunchConfiguration('sim').perform(context)
    if want != 'auto':
        return want == 'true'
    try:
        get_package_share_directory('rover_simulation')
        return True
    except PackageNotFoundError:
        return False


def _mission(context):
    bringup = get_package_share_directory('rover_bringup')
    arch = get_package_share_directory('arch_missions')
    name = LaunchConfiguration('run_name').perform(context) or time.strftime('%Y-%m-%d_%H-%M-%S')
    run_dir = os.path.join(os.path.expanduser('~/rover_maps'), 'site_prep_' + name)
    loop = LaunchConfiguration('loop_closure').perform(context) == 'true'
    sim = is_sim(context)
    st = {'use_sim_time': sim}
    world = LaunchConfiguration('world').perform(context)
    sx, sy, syaw = [float(v) for v in
                    LaunchConfiguration('start_pose').perform(context).strip('[] ').split(',')]
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, 'start_area.yaml'), 'w') as f:
        f.write('# rover start pose in the start-area frame (rule 11.7.3), set by start_pose:=\n'
                f'start_pose_in_area: {{x: {sx}, y: {sy}, yaw_deg: {syaw}}}\n'
                'tf: start_area -> map (map = SC-PGO frame = FAST-LIO odom at start)\n')
    area_tf = Node(package='tf2_ros', executable='static_transform_publisher', name='start_area_tf',
                   arguments=['--x', str(sx), '--y', str(sy), '--yaw', str(math.radians(syaw)),
                              '--frame-id', 'start_area', '--child-frame-id', 'map'],
                   parameters=[st])

    saver = Node(package='rover_bringup', executable='map_saver_3d.py', name='map_saver_3d',
                 parameters=[st, {'run_dir': run_dir, **(
                     {'map_topic': '/aft_pgo_map', 'path_topic': '/aft_pgo_path', 'mode': 'latest'}
                     if loop else {'map_topic': '/cloud_registered', 'path_topic': '/path',
                                   'mode': 'accumulate', 'voxel': 0.10})}],
                 output='screen')
    dense = Node(package='rover_mission', executable='dense_map.py', name='dense_map',
                 parameters=[st, {'run_dir': run_dir, 'start_pose': [sx, sy, syaw],
                                  'reliable_qos': sim}],       # the gz bridge publishes reliable
                 output='screen')
    cubes = Node(package='arch_missions', executable='cube_detector.py', name='cube_detector',
                 parameters=[st, {'report_frame': 'start_area', 'output_dir': run_dir,
                                  'reliable_qos': sim,         # the gz bridge publishes reliable
                                  # graded against the generator's ground truth (sim only)
                                  'ground_truth_file': os.path.join(
                                      arch, 'worlds', 'arch_site_prep_ground_truth.yaml')
                                  if sim and world == 'arch_site_prep' else ''}],
                 output='screen')
    rviz = Node(package='rviz2', executable='rviz2', name='rviz_site_prep',
                arguments=['-d', os.path.join(arch, 'rviz', 'site_prep_mapping.rviz')],
                parameters=[st], output='screen')
    extra = [TimerAction(period=40.0, actions=[rviz])] \
        if sim and LaunchConfiguration('rviz').perform(context) == 'true' else []
    host = 'localhost' if sim else '<jetson-ip>'
    if sim:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim_bringup.launch.py')),
            launch_arguments={
                'world': world, 'navigation': 'false',
                'loop_closure': LaunchConfiguration('loop_closure'),
                'gz_gui': LaunchConfiguration('gz_gui'), 'web_gui': 'true',
                'rviz': 'false', 'map_saver': 'false',
            }.items())
        t_cubes, t_maps = 0.0, 34.0         # FAST-LIO starts at 30 s
    else:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'real_bringup.launch.py')),
            launch_arguments={
                'nav': 'gseg', 'navigation': 'false',
                'loop_closure': LaunchConfiguration('loop_closure'),
                'zed': 'true', 'zed_params': 'zed2i_mapping.yaml',
                'rviz': 'false', 'map_saver': 'false',
                'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
            }.items())
        t_cubes, t_maps = 6.0, 12.0         # ZED up at 2 s, FAST-LIO by ~10 s
    return extra + [
        LogInfo(msg='\033[1;36m\n  ARCh SITE PREPARATION - mapping mission '
                    f'({"simulation" if sim else "real rover"})\n'
                    f'  run folder : {run_dir}\n'
                    f'  drive      : http://{host}:8080  (or teleop on /cmd_vel_key)\n'
                    f'  cubes      : http://{host}:8082  (click a cube, press R/G/B/W)\n'
                    f'  Foxglove   : ws://{host}:8765  (ARCh_site_prep_layout.json)\n'
                    '  Nav2       : not started (mapping only, you drive)\n'
                    '  HOLD STILL : ~100 s after FAST-LIO starts (it initialises gravity and\n'
                    '               heading; moving early tilts the whole map and the cubes)\n'
                    '  after      : ros2 run arch_missions map_report.py\033[0m\n'),
        stack,
        area_tf,
        TimerAction(period=t_cubes, actions=[cubes]),
        TimerAction(period=t_maps, actions=[saver, dense]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='auto', choices=['auto', 'true', 'false'],
                              description='auto: simulation where rover_simulation is '
                                          'installed, else the real rover.'),
        DeclareLaunchArgument('world', default_value='arch_site_prep',
                              description='Simulation only: any sim_bringup world.'),
        DeclareLaunchArgument('loop_closure', default_value='true',
                              description='SC-PGO / ScanContext loop closure for the map.'),
        DeclareLaunchArgument('gz_gui', default_value='false',
                              description='Simulation only: Gazebo GUI (halves the lidar rate).'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Simulation only: RViz (Foxglove is always on).'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Real rover with no CAN adapter (mock_components).'),
        DeclareLaunchArgument('start_pose', default_value='[0.0, 0.0, 0.0]',
                              description='Rover start pose [x, y, yaw_deg] in the briefing\'s '
                                          'start-area frame (rule 11.7.3).'),
        DeclareLaunchArgument('run_name', default_value='',
                              description='Run folder suffix (default: date_time).'),
        OpaqueFunction(function=_mission),
    ])
