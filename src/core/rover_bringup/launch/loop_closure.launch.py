"""ScanContext / SC-PGO loop closure: publishes map -> odom.

Kept as its own stage because nothing else depends on it. Nav2 here runs
entirely in the odom frame, so navigation works with or without this running;
what it adds is a drift-corrected map frame for long missions and for anything
that wants a globally consistent pose.

It must start AFTER localisation: it consumes FAST-LIO's /Odometry and
/cloud_registered_body.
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
                [FindPackageShare('aloam_velodyne'), 'launch',
                 'scan_context.launch.py'])]),
            launch_arguments={'use_sim_time': use_sim_time}.items()),
    ])
