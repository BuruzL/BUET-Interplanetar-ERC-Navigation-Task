"""Mapping + SLAM only: lidar, FAST-LIO (with TF) and ScanContext loop closure.

    ros2 launch rover_bringup slam.launch.py                        # FAST-LIO + ScanContext
    ros2 launch rover_bringup slam.launch.py scan_context:=false    # FAST-LIO only
    ros2 launch rover_bringup slam.launch.py rviz:=true

No ros2_control, no EKF, no FastDEM, no Nav2. Keep the rover still for the
first ~10 s.

TF tree:
    map --(SC-PGO, loop-closure corrections)--> odom
    odom --(FAST-LIO, publish_tf:=true)--> base_footprint --(URDF)--> livox_frame, ...
With scan_context:=false an identity map -> odom is published instead, so
RViz works with either map or odom as the fixed frame.

Start-up order:
    0 s   Livox driver, robot_state_publisher      (lio_mapping.launch.py)
    3 s   FAST-LIO                                 (lio_mapping.launch.py)
    8 s   SC-PGO: /Odometry + /cloud_registered_body -> map -> odom,
          /aft_pgo_map (loop-closed map). octomap_server (/map 2-D occupancy)
          is off: SC-PGO's scan_context.launch.py octomap:=true to get it
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('rover_bringup'), 'launch')

    def stage(name, args, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=args.items(), condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('scan_context', default_value='true',
                              description='SC-PGO loop closure (publishes map -> odom).'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='Start the Livox driver here.'),
        DeclareLaunchArgument('publish_tf', default_value='true',
                              description='FAST-LIO broadcasts odom -> base_footprint.'),
        DeclareLaunchArgument('config_file', default_value='mid360.yaml'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description='foxglove_bridge on ws://<jetson-ip>:8765 (view only).'),

        # Foxglove bridge: view-only, whitelisted topics (foxglove.launch.py)
        stage('foxglove.launch.py', {}, IfCondition(LaunchConfiguration('foxglove'))),

        # Livox driver + robot_state_publisher + FAST-LIO (with TF) + RViz.
        stage('lio_mapping.launch.py', {
            'lidar': LaunchConfiguration('lidar'),
            'publish_tf': LaunchConfiguration('publish_tf'),
            'config_file': LaunchConfiguration('config_file'),
            'rviz': LaunchConfiguration('rviz')}),

        # SC-PGO needs /Odometry and /cloud_registered_body, so it starts
        # after FAST-LIO has initialised.
        TimerAction(period=8.0, actions=[
            stage('loop_closure.launch.py', {'use_sim_time': 'false'},
                  IfCondition(LaunchConfiguration('scan_context')))]),

        # This run's 3-D map -> ~/rover_maps/<date_time>/map.pcd, on Ctrl+C + every 60 s
        Node(package='rover_bringup', executable='map_saver_3d.py', name='map_saver_3d',
             parameters=[{'map_topic': '/aft_pgo_map', 'path_topic': '/aft_pgo_path',
                          'mode': 'latest'}],
             condition=IfCondition(LaunchConfiguration('scan_context')), output='screen'),
        Node(package='rover_bringup', executable='map_saver_3d.py', name='map_saver_3d',
             parameters=[{'map_topic': '/cloud_registered', 'path_topic': '/path',
                          'mode': 'accumulate', 'voxel': 0.10}],
             condition=UnlessCondition(LaunchConfiguration('scan_context')), output='screen'),

        # Without loop closure keep a map frame anyway (identity), so RViz
        # configs and tools that use "map" still resolve.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_odom_identity',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             condition=UnlessCondition(LaunchConfiguration('scan_context')),
             output='screen'),
    ])
