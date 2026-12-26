#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    save_directory = LaunchConfiguration('save_directory')
    keyframe_meter_gap = LaunchConfiguration('keyframe_meter_gap')
    sc_dist_thres = LaunchConfiguration('sc_dist_thres')
    sc_max_radius = LaunchConfiguration('sc_max_radius')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_save_directory = DeclareLaunchArgument(
        'save_directory',
        default_value=os.path.join(os.path.expanduser('~'), 'sc_pgo_data') + os.sep,
        description='Directory SC-PGO saves keyframe poses/scans to. Must end with /.'
    )
    declare_keyframe_meter_gap = DeclareLaunchArgument(
        'keyframe_meter_gap', default_value='1.0',   # indoor+outdoor (was 0.5)
        description='Save a new keyframe every N meters of travel.'
    )
    declare_sc_dist_thres = DeclareLaunchArgument(
        'sc_dist_thres', default_value='0.3',
        description='Scan Context loop-acceptance distance. 0.1-0.15 without a '
                    'robust kernel; 0.4-0.6 with one. Verified wired: '
                    'laserPosegraphOptimization.cpp reads it and calls '
                    'scManager.setSCdistThres().'
    )
    declare_sc_max_radius = DeclareLaunchArgument(
        'sc_max_radius', default_value='80.0',
        description='Scan Context descriptor radius. ~80 outdoor, ~20-40 indoor.'
    )

    # OctoMap of the SC-PGO map + its 2-D projection on /map. Off by default:
    # nothing on the rover uses it (Nav2 has its own costmaps) and it re-inserts
    # the whole, growing /aft_pgo_map at 5 cm - CPU that grows with the map.
    declare_octomap = DeclareLaunchArgument(
        'octomap', default_value='false',
        description='octomap_server on /aft_pgo_map -> /map (2-D projection) + /octomap_*.'
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Set true if running against Gazebo/sim time.'
    )

    sc_pgo_node = Node(
        package='aloam_velodyne',
        executable='alaserPGO',
        name='laserPGO',            
        output='screen',
        parameters=[{
            'save_directory': save_directory,
            'keyframe_meter_gap': keyframe_meter_gap,
            'keyframe_deg_gap': 20.0,                                   
            'sc_dist_thres': sc_dist_thres,
            'sc_max_radius': sc_max_radius,
            'mapviz_filter_size': 0.05,
            'use_sim_time': use_sim_time,
        }],
        remappings=[
            # SC-PGO's hardcoded subscription topics -> your FAST-LIO2 topics.
            ('/aft_mapped_to_init', '/Odometry'),
            ('/velodyne_cloud_registered_local', '/cloud_registered_body')
            # /gps/fix intentionally left unmapped -- no GPS hardware. useGPS is
            # hardcoded true in source but harmlessly no-ops with an empty gpsBuf.
        ],
    )

    octomap_node = Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            output='screen',
            condition=IfCondition(LaunchConfiguration('octomap')),
            parameters=[{
            'resolution': 0.05,
            'frame_id': 'map',
            'base_frame_id': 'base_footprint',
            'pointcloud_min_z': 0,
            'pointcloud_max_z': 2.0,
            'occupancy_min_z': -0.05,
            'occupancy_max_z': 1.5,
            'use_sim_time': use_sim_time,
            }],
            remappings=[
                ('cloud_in', '/aft_pgo_map'),
                ('projected_map', '/map')
            ],
        )
    

    return LaunchDescription([
        declare_save_directory,
        declare_keyframe_meter_gap,
        declare_sc_dist_thres,
        declare_sc_max_radius,
        declare_use_sim_time,
        declare_octomap,
        sc_pgo_node,
        octomap_node,
    ])