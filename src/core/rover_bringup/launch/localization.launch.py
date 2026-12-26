"""FAST-LIO localisation plus the cloud helpers Nav2 depends on.

Deliberately contains no Nav2: localisation and navigation are separate so
either can be restarted without the other.

Same switches on the real rover and in simulation:
  publish_tf:=true   FAST-LIO broadcasts odom -> base_footprint itself (no EKF;
                     sim_bringup ekf:=false, the default)
  downsample:=false  no cloud_downsample.py -> /fastdem/input_cloud: only
                     FastDEM (nav:=fdem) needs it; GSeg3D voxelises
                     FAST-LIO's scan itself (nav:=gseg)
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    fast_lio_share = get_package_share_directory('fast_lio')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Wall time on the rover; sim_bringup passes true (Gazebo /clock).'),
        DeclareLaunchArgument(
            'config_file', default_value='mid360.yaml',
            description='mid360.yaml for the rover; sim_bringup passes mid360_sim.yaml.'),
        DeclareLaunchArgument(
            'downsample', default_value='true',
            description='cloud_downsample.py -> /fastdem/input_cloud (FastDEM needs it). '
                        'false for nav:=gseg: GSeg3D downsamples in C++ itself.'),
        DeclareLaunchArgument(
            'publish_tf', default_value='false',
            description='FAST-LIO broadcasts odom -> base_footprint itself. '
                        'false when the EKF owns that transform.'),

        # SIMULATION ONLY: Gazebo publishes a plain PointCloud2, FAST-LIO wants a
        # Livox CustomMsg. On the rover livox_ros_driver2 publishes /livox/lidar
        # directly (ros2 launch livox_ros_driver2 msg_MID360_launch.py).
        Node(
            package='fast_lio', executable='pc2_to_livox.py',
            name='pc2_to_livox_converter',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(use_sim_time),
            output='screen'),

        Node(
            package='fast_lio', executable='fastlio_mapping',
            # Real-time round-robin prio 10 (below ros2_control's 50): another
            # heavy process (the ZED) can no longer starve FAST-LIO into
            # IMU/lidar desync. Falls back to normal scheduling if RT is not
            # permitted (user not in the 'realtime' group / not re-logged in).
            prefix='bash -c \'if chrt -r 10 true 2>/dev/null; then exec chrt -r 10 "$0" "$@"; '
                   'else exec "$0" "$@"; fi\'',
            parameters=[PathJoinSubstitution([fast_lio_share, 'config', config_file]),
                        {'use_sim_time': use_sim_time,
                         'publish.tf_en': ParameterValue(
                             LaunchConfiguration('publish_tf'), value_type=bool)}],
            output='screen'),

        # Voxel-downsample the deskewed body-frame cloud to FastDEM's map
        # resolution before integration. FastDEM has no downsampling parameter,
        # and /cloud_registered_body is the FULL undistorted cloud.
        Node(
            package='fast_lio', executable='cloud_downsample.py',
            name='cloud_downsample',
            parameters=[{'use_sim_time': use_sim_time,
                         'voxel_size': 0.1}],   # == FastDEM map resolution
            condition=IfCondition(LaunchConfiguration('downsample')),
            output='screen'),
    ])
