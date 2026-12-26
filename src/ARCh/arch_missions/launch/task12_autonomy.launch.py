"""ARCh TASK 12 - EXCAVATION & AUTONOMY, autonomous phase (rule 12.5). Sim and real rover.
The rover drives itself: behaviour tree + Nav2 (nav:=gseg). No hands after it moves.

RUN    (sim:=auto, the default: simulation where rover_simulation is installed -
        the laptop - and the real rover where it is not - the Jetson build)
    ros2 launch arch_missions task12_autonomy.launch.py                       # starts by itself
    ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true       # arena frame from wall tags
    ros2 launch arch_missions task12_autonomy.launch.py gz_gui:=true          # sim: watch Gazebo too
  competition (set everything up, then start it with the service call - rule 12.5.2):
    ros2 launch arch_missions task12_autonomy.launch.py apriltags:=true auto_start:=false
        ros2 service call /mission/start std_srvs/srv/Trigger              # the hands-off moment
    ros2 launch arch_missions task12_autonomy.launch.py excavation:=external  # real scoop driver

VIEW     Foxglove ws://<host>:8765, layout ARCh/arch_missions/foxglove/ARCh_task12_layout.json
WATCH    behaviour tree + score  http://<host>:8090   (Groot2: port 1667)

WHAT RUNS
  sim_bringup       (sim) arch_indoor world, FAST-LIO2, Nav2 (nav:=gseg)
  real_bringup      (real) drivetrain (CAN), Mid-360 + FAST-LIO2, Nav2 (nav:=gseg);
                    the ZED 2i too with apriltags:=true
  mission_bt        behavior_trees/task12_mission.xml: A1 leave start -> A2 through the
                    OZ into the RAZ -> repeat {A3 dig, A4 dump in the BCZ} while time
                    allows -> stow
  excavation_server DUMMY 'excavate' action (excavation:=external when the real
                    mechanism driver provides it)
  bt_viewer         live tree + score card in the browser

ZONES / POSES  config/task12_mission.yaml (mission_params:=...), arena coordinates:
copy the organisers' schematic into it on the day. apriltags:=true ties the map to
the arena through the wall tags; without it the mission uses the known start pose.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
    mission = get_package_share_directory('arch_missions')
    sim = is_sim(context)
    st = {'use_sim_time': sim}
    if sim:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim_bringup.launch.py')),
            launch_arguments={
                'world': 'arch_indoor', 'nav': 'gseg', 'navigation': 'true',
                'loop_closure': LaunchConfiguration('loop_closure'),
                'gz_gui': LaunchConfiguration('gz_gui'), 'rviz': LaunchConfiguration('rviz'),
                'web_gui': 'true', 'map_saver': 'false',
            }.items())
    else:
        stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'real_bringup.launch.py')),
            launch_arguments={
                'nav': 'gseg', 'navigation': 'true',
                'loop_closure': LaunchConfiguration('loop_closure'),
                'zed': LaunchConfiguration('apriltags'),
                'rviz': 'false',                 # no RViz on the Jetson: Foxglove
                'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
                'map_saver': 'false',
            }.items())
    # simulation brings the stack up ~4x slower (Gazebo first, FAST-LIO at 30 s)
    t_tags, t_bt = (35.0, 40.0) if sim else (10.0, 20.0)
    return [
        LogInfo(msg=f'\033[1;36m  ARCh Task 12 - {"SIMULATION" if sim else "REAL ROVER"}\033[0m'),
        stack,
        # viewer and dummy excavation on WALL time: neither needs /clock, and
        # every Python node that follows sim time pays for the physics-rate /clock
        Node(package='rover_mission', executable='bt_viewer.py', name='bt_viewer',
             parameters=[{'port': ParameterValue(LaunchConfiguration('viewer_port'), value_type=int)}],
             output='screen'),
        Node(package='arch_missions', executable='excavation_server.py', name='excavation_server',
             condition=IfCondition(PythonExpression(
                 ["'", LaunchConfiguration('excavation'), "' == 'dummy'"])),
             output='screen'),
        TimerAction(period=t_tags, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'apriltag.launch.py')),
            launch_arguments={'sim': str(sim).lower(), 'use_sim_time': str(sim).lower(),
                              'world_frame': 'map', 'rviz': 'false', 'overlay': 'false',
                              'tags_file': os.path.join(mission, 'config', 'arena_tags.yaml'),
                              }.items(),
            condition=IfCondition(LaunchConfiguration('apriltags')))]),
        # the tree's WaitForSystem holds it until Nav2 and localisation are up
        TimerAction(period=t_bt, actions=[Node(
            package='arch_missions', executable='mission_bt', name='mission_bt',
            parameters=[LaunchConfiguration('mission_params'), st,
                        {'auto_start': ParameterValue(LaunchConfiguration('auto_start'),
                                                      value_type=bool)}],
            output='screen')]),
    ]


def generate_launch_description():
    mission = get_package_share_directory('arch_missions')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='auto', choices=['auto', 'true', 'false'],
                              description='auto: simulation where rover_simulation is '
                                          'installed, else the real rover.'),
        # NOT 'params_file': launch arguments are global, and navigation.launch.py
        # reads 'params_file' as its Nav2 config.
        DeclareLaunchArgument('mission_params',
                              default_value=os.path.join(mission, 'config', 'task12_mission.yaml')),
        DeclareLaunchArgument('auto_start', default_value='true'),
        DeclareLaunchArgument('excavation', default_value='dummy', choices=['dummy', 'external'],
                              description='dummy: excavation_server.py. external: your mechanism '
                                          'driver serves the excavate action.'),
        DeclareLaunchArgument('apriltags', default_value='false',
                              description='AprilTag arena localisation (arena -> map); on the '
                                          'real rover it also starts the ZED 2i.'),
        DeclareLaunchArgument('loop_closure', default_value='true',
                              description='SC-PGO / ScanContext (map -> odom); the AprilTag fix '
                                          'is published as arena -> map on top of it.'),
        DeclareLaunchArgument('gz_gui', default_value='false', description='Simulation only.'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Simulation only: RViz (Foxglove is always on).'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Real rover with no CAN adapter (mock_components).'),
        DeclareLaunchArgument('viewer_port', default_value='8090'),
        OpaqueFunction(function=_mission),
    ])
