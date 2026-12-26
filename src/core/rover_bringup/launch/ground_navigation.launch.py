"""Nav2 with GROUND SEGMENTATION (sim_bringup / real_bringup nav:=gseg, the default).

    ros2 launch rover_bringup ground_navigation.launch.py     # on a running
                                                              # FAST-LIO stack
A separate Nav2 setup for lidar navigation that replaces FastDEM + the
rover_terrain_layer with the Nav2 ground consistency layer:
  https://docs.nav2.org/lyrical/tutorials/general_tutorials/navigation2_with_ground_consistency_layer/navigation2_with_ground_consistency_layer/

  ground_segmentation (GSeg3D, dfki-ric/ground_segmentation_ros2)
      /cloud_registered_body (FAST-LIO deskewed scan in base_footprint, rover
                              body removed by FAST-LIO's self filter; GSeg3D
                              voxelises it to 0.10 m itself)
   -> /ground_segmentation/ground_points, /ground_segmentation/obstacle_points
  body_mask.py
   -> /ground_segmentation/obstacle_points_masked (rover's own wheels removed)
  Nav2 (navigation.launch.py) with nav2_params_ground.yaml: both costmaps use
      nav2_ground_consistency_costmap_plugin::GroundConsistencyLayer

Needs FAST-LIO running (odom -> base_footprint and /cloud_registered_body, both
from localization.launch.py) and map -> odom (SC-PGO, or the identity
static transform sim_bringup starts with loop_closure:=false). Segmentation tuning: config/ground_segmentation.yaml;
layer tuning: config/nav2_params_ground.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rover_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # FAST-LIO's deskewed scan, base_footprint frame, rover body already
        # removed by FAST-LIO's self filter; GSeg3D voxelises it (0.10 m, C++).
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered_body',
                              description='Input PointCloud2 (base_footprint frame).'),
        DeclareLaunchArgument(
            'seg_params', default_value=os.path.join(share, 'config', 'ground_segmentation.yaml')),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'nav2_params_ground.yaml')),

        Node(package='ground_segmentation_ros2', executable='ground_segmentation_ros2_node',
             name='ground_segmentation',
             parameters=[LaunchConfiguration('seg_params'),
                         {'use_sim_time': LaunchConfiguration('use_sim_time')}],
             remappings=[('/ground_segmentation/input_pointcloud',
                          LaunchConfiguration('cloud_topic'))],
             output='screen'),

        # the rover's own body out of the obstacle points (Nav2 input only)
        Node(package='rover_bringup', executable='body_mask.py', name='body_mask',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),

        # Nav2 a moment later, so the layers have segmented clouds from the start
        TimerAction(period=3.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'params_file': LaunchConfiguration('params_file')}.items())]),
    ])
