"""FastDEM elevation mapping in LOCAL / robot-centric mode.

Separate from localisation so the elevation pipeline can be restarted without
disturbing FAST-LIO.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution(
                [FindPackageShare('fastdem_ros2'), 'launch', 'run.launch.py'])]),
            # global_mapping stays false: LOCAL mode is required so the grid is
            # driven by FAST-LIO's continuous odom -> base_footprint and never
            # by ScanContext's jumping map -> odom.
            launch_arguments={'use_sim_time': use_sim_time,
                              'global_mapping': 'false',
                              'rviz': 'false'}.items()),
    ])
