"""Autonomous frontier exploration.

Run this AFTER rover_bringup sim_bringup.launch.py or real_bringup.launch.py: it needs the global costmap
and the navigate_to_pose action server, and it drives the rover by sending
Nav2 goals rather than velocities.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rover_exploration')
    default_params = os.path.join(share, 'config', 'exploration.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='false on the real rover'),
        DeclareLaunchArgument('params_file', default_value=default_params),

        Node(
            package='rover_exploration',
            executable='frontier_explorer.py',
            name='frontier_explorer',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
    ])
