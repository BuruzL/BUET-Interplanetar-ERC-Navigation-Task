"""Launch file for FastDEM elevation mapping node."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _launch_setup(context, *args, **kwargs):
    global_mapping = LaunchConfiguration('global_mapping').perform(context) == 'true'
    input_scan = LaunchConfiguration('input_scan').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'

    pkg_share = get_package_share_directory('fastdem_ros2')

    config_name = 'global_mapping.yaml' if global_mapping else 'local_mapping.yaml'
    rviz_name = 'fastdem_global.rviz' if global_mapping else 'fastdem_local.rviz'
    config_file = os.path.join(pkg_share, 'config', config_name)
    rviz_config = os.path.join(pkg_share, 'launch', 'rviz', rviz_name)
    costmap_params = os.path.join(pkg_share, 'config', 'fastdem_costmap.yaml')
    gridmap_params = os.path.join(pkg_share, 'config', 'gridmap.yaml')

    # Node parameters
    node_params = {
        'config_file': config_file,
        'use_sim_time': use_sim_time,
    }
    if input_scan:
        node_params['input_scan'] = input_scan

    fastdem_node = Node(
        package='fastdem_ros2',
        executable='fastdem_node',
        name='fastdem',
        output='screen',
        parameters=[node_params],
    )

    # Slope -> traversability -> OccupancyGrid. This is what makes the global
    # plan terrain aware: nav2's global costmap runs a StaticLayer pointed at
    # this node's output. Publishing raw elevation as an OccupancyGrid instead
    # would encode HEIGHT, not traversability, and turn every hill lethal.
    costmap_node = Node(
        package='fastdem_ros2',
        executable='gridmap_to_costmap',
        name='gridmap_to_costmap',
        output='screen',
        parameters=[costmap_params, {'use_sim_time': use_sim_time}],
    )

    grid_map_visualization_node = Node(
        package='grid_map_visualization',
        executable='grid_map_visualization',
        name='grid_map_visualization',
        output='screen',
        # use_sim_time was missing here, so this node alone ran on wall time
        # while every other node ran on /clock.
        parameters=[gridmap_params, {'use_sim_time': use_sim_time}],
    )


    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # gridmap_to_costmap is intentionally NOT launched: rover_terrain_layer
    # subscribes to the grid_map directly and costs slope/step/roughness itself,
    # which that node cannot do (it only thresholds elevation steps).
    return [fastdem_node, grid_map_visualization_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            # LOCAL mode. Deliberate: ScanContext's map->odom correction jumps
            # on loop closure, and integrating in the map frame would tear the
            # elevation grid. Local mode is driven by odom->base_footprint only.
            'global_mapping', default_value='false',
            description='Enable global (fixed-origin) mapping mode'),
        DeclareLaunchArgument(
            'input_scan', default_value='',
            description='Override input topic (empty = use config)'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Launch RViz2 for visualization'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation (Gazebo) clock'),
        OpaqueFunction(function=_launch_setup),
    ])