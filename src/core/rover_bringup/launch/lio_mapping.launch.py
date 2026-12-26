"""Lidar + FAST-LIO only: map and localise with nothing else running.

    ros2 launch rover_bringup lio_mapping.launch.py            # driver + TF + FAST-LIO
    ros2 launch rover_bringup lio_mapping.launch.py rviz:=true
    ros2 launch rover_bringup lio_mapping.launch.py lidar:=false   # driver already running

Starts the Livox Mid-360 driver (CustomMsg, xfer_format 1), robot_state_publisher
(FAST-LIO looks up base_footprint -> imu_link from the URDF, so the lidar mount
lives in exactly one place) and fastlio_mapping with mid360.yaml. No
ros2_control, no EKF, no Nav2. Keep the rover still for the first ~10 s.

With no EKF running, FAST-LIO itself broadcasts odom -> base_footprint here
(publish_tf:=true, the default), so the URDF tree hangs off odom and RViz can
use odom as the fixed frame. mid360.yaml keeps tf_en: false because in
real_bringup the EKF is the only publisher of that transform.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    fast_lio_share = get_package_share_directory('fast_lio')
    livox_launch = os.path.join(get_package_share_directory('livox_ros_driver2'),
                                'launch_ROS2', 'msg_MID360_launch.py')

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution(
            [FindPackageShare('rover_description'), 'urdf', 'rover.urdf.xacro']),
        ' use_mock_hardware:=true']), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true',
                              description='Start the Livox driver here.'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('config_file', default_value='mid360.yaml'),
        DeclareLaunchArgument('publish_tf', default_value='true',
                              description='FAST-LIO broadcasts odom -> base_footprint.'),
        # TEMPORARY - part of the DUMMY JOINT STATES block below.
        DeclareLaunchArgument('dummy_joints', default_value='true',
                              description='Publish every movable joint at 0 so the '
                                          'wheels show in RViz (no ros2_control here).'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(livox_launch),
                                 condition=IfCondition(LaunchConfiguration('lidar'))),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen'),
        # The two passive rocker joints; without them the wheel links are
        # missing from TF (does not affect FAST-LIO, only the RViz model).
        Node(package='rover_bringup', executable='suspension_state_publisher.py',
             name='suspension_state_publisher', parameters=[{'rate': 20.0}],
             output='screen'),

        # ==================== DUMMY JOINT STATES (TEMPORARY) ====================
        # Mapping runs without ros2_control, so nothing publishes the 8 steering
        # / drive joints and robot_state_publisher cannot place the wheel links:
        # the wheels are missing from TF and RViz. joint_state_publisher fills
        # /joint_states with every movable joint at 0 (wheels straight, not
        # spinning). Purely cosmetic - FAST-LIO does not use these joints.
        # It also publishes the two rocker joints at 0, duplicating
        # suspension_state_publisher above with the same values (harmless).
        # Do NOT run this alongside real_bringup / ros2_control: it would fight
        # joint_state_broadcaster for /joint_states.
        # TO REMOVE: delete this block and the 'dummy_joints' argument above.
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='dummy_joint_state_publisher',
             parameters=[{'rate': 20}],
             condition=IfCondition(LaunchConfiguration('dummy_joints')),
             output='screen'),
        # ================== END DUMMY JOINT STATES (TEMPORARY) ==================

        # Give the driver a moment to start streaming before FAST-LIO
        # initialises gravity from the first IMU samples.
        TimerAction(period=3.0, actions=[
            Node(package='fast_lio', executable='fastlio_mapping',
                 parameters=[PathJoinSubstitution(
                     [fast_lio_share, 'config', LaunchConfiguration('config_file')]),
                     {'publish.tf_en': ParameterValue(
                         LaunchConfiguration('publish_tf'), value_type=bool)}],
                 output='screen'),
        ]),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(fast_lio_share, 'rviz', 'fastlio.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')),
             output='screen'),
    ])
