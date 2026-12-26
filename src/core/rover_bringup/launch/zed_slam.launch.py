"""ZED 2i SLAM for ZED navigation (real_bringup nav:=zed).

    ros2 launch rover_bringup zed_slam.launch.py                 # new map each start
    ros2 launch rover_bringup zed_slam.launch.py new_map:=false  # continue the saved map
    ros2 launch rover_bringup zed_slam.launch.py localization_only:=true

Expects the ZED wrapper running with positional tracking ON and the patched
base frame (zed2i_localization.yaml): it publishes odom -> base_footprint;
its own map TF is OFF. This file adds:

  rgbd_sync (rtabmap_sync)  rgb + depth + camera_info -> /rtabmap/rgbd_image
  rtabmap   (rtabmap_slam)  visual RGB-D + laser-scan SLAM with loop closure:
                            map -> odom (TF), /map (2-D occupancy from the
                            SCAN, the Nav2 map)
  map_assembler             3-D model from the depth images, loop-closure
                            corrected, NOT used by Nav2: /rtabmap/cloud_map,
                            /rtabmap/octomap_* (view in RViz)
  pointcloud_to_laserscan   ZED depth cloud -> /scan in zed2i_camera_center (plane at
                            the camera; obstacles 0.25-0.90 m above the ground,
                            +-55 deg = the camera's view) for Nav2 + RTAB-Map

Map database: ~/.ros/rtabmap_rover.db
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ZED = '/zed2i/zed_node'
# The main rtabmap's grid comes from the SCAN (Grid/Sensor 0); its cloud /
# octomap outputs would be that flat slice, so they move to /rtabmap/scan/...
# and map_assembler publishes the real 3-D model under the usual names.
SCAN_ONLY_OUTPUTS = ['cloud_map', 'cloud_obstacles', 'cloud_ground', 'octomap_full',
                     'octomap_binary', 'octomap_occupied_space', 'octomap_obstacles',
                     'octomap_ground', 'octomap_empty_space', 'octomap_grid',
                     'octomap_global_frontier_space']
MAP_3D = {
    'regenerate_local_grids': True,     # re-make local grids with the params below
    'Grid/Sensor': '1',                 # depth image
    'Grid/3D': 'true',                  # keep heights (false = flattened to xy)
    'Grid/CellSize': '0.05',
    'Grid/DepthDecimation': '4',
    'Grid/RangeMax': '5.0',
    'Grid/MaxGroundHeight': '0.05',
    'Grid/MaxObstacleHeight': '2.5',
    'Grid/NormalsSegmentation': 'false',
    'Grid/RayTracing': 'false',
}
ZED_HEIGHT = 0.673   # zed2i_camera_center above base_footprint (rover.urdf.xacro)


def _rtabmap(context):
    new_map = LaunchConfiguration('new_map').perform(context) == 'true'
    loc_only = LaunchConfiguration('localization_only').perform(context) == 'true'
    db = os.path.expanduser(LaunchConfiguration('database_path').perform(context))
    params = {
        'frame_id': 'base_footprint',
        'odom_frame_id': 'odom',            # odometry from TF (the ZED)
        'map_frame_id': 'map',
        'publish_tf': True,                 # RTAB-Map owns map -> odom
        'subscribe_rgbd': True,
        'subscribe_scan': True,             # /scan (pointcloud_to_laserscan)
        'qos_scan': 2,                      # best effort, like the scan publisher
        'approx_sync': True,
        'queue_size': 10,
        'qos': 2,                           # best effort, matches rgbd_sync
        'wait_for_transform': 0.3,
        'database_path': db,
        # --- RTAB-Map core (strings, as rtabmap expects) ---
        'Mem/IncrementalMemory': 'false' if loc_only else 'true',
        'Mem/InitWMWithAllNodes': 'true' if loc_only else 'false',
        'Mem/SaveDepth16Format': 'true',    # 16-bit mm depth: keeps the fast .rvl
                                            # compression (loses only > 65 m)
        'Rtabmap/DetectionRate': '1',       # loop-closure detection rate (Hz)
        'RGBD/LinearUpdate': '0.10',        # add a node every 10 cm ...
        'RGBD/AngularUpdate': '0.10',       # ... or 0.1 rad
        'RGBD/OptimizeFromGraphEnd': 'false',
        'Reg/Strategy': '0',                # visual registration
        'Reg/Force3DoF': 'false',           # full 3-D (slopes, ramps)
        'Vis/MinInliers': '15',
        'Kp/MaxFeatures': '400',
        # --- laser scan: proximity detection (ICP) between nearby nodes ---
        'RGBD/ProximityBySpace': 'true',
        'RGBD/NeighborLinkRefining': 'false',  # true = ICP-refine every ZED odom
                                            # step with the scan (only 110 deg wide:
                                            # leave off unless odom drifts)
        'Icp/VoxelSize': '0.05',
        'Icp/MaxCorrespondenceDistance': '0.1',
        # --- occupancy grid for Nav2 (global costmap static layer): LASER SCAN
        #     only, like the costmap obstacle layers (no depth point cloud) ---
        'Grid/Sensor': '0',                 # 0 scan, 1 depth, 2 both
        'Grid/3D': 'false',                 # 2-D projection for Nav2 ...
        'Grid/CellSize': '0.10',            # ... at the costmap resolution
        'Grid/RangeMax': '5.0',
        'Grid/MaxGroundHeight': '0.05',
        'Grid/MaxObstacleHeight': '1.0',
        'Grid/NormalsSegmentation': 'false',
        'Grid/RayTracing': 'true',          # free space between camera and hits
    }
    args = ['--delete_db_on_start'] if (new_map and not loc_only) else []
    return [Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap',
                 namespace='rtabmap', parameters=[params], arguments=args,
                 remappings=[('rgbd_image', '/rtabmap/rgbd_image'),
                             ('scan', '/scan'),
                             ('map', '/map'),     # 2-D scan grid -> Nav2
                             *[(t, f'scan/{t}') for t in SCAN_ONLY_OUTPUTS]],
                 output='screen'),
            # 3-D MODEL, never used by Nav2: rebuilds every map node's local
            # grid from its DEPTH image (RTAB-Map stores it with the node) and
            # follows loop closures: /rtabmap/cloud_map, /rtabmap/octomap_*
            Node(package='rtabmap_util', executable='map_assembler', name='map_assembler',
                 namespace='rtabmap', parameters=[MAP_3D],
                 remappings=[('mapData', '/rtabmap/mapData'),
                             # its 2-D projections: renamed so nothing takes
                             # them for the Nav2 map
                             ('map', 'map_3d/map'), ('grid_prob_map', 'map_3d/grid_prob_map'),
                             ('octomap_grid', 'map_3d/octomap_grid')],
                 output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('new_map', default_value='true',
                              description='Start a fresh map (deletes the database).'),
        DeclareLaunchArgument('localization_only', default_value='false',
                              description='Localise in the saved map, do not extend it.'),
        DeclareLaunchArgument('database_path', default_value='~/.ros/rtabmap_rover.db'),

        Node(package='rtabmap_sync', executable='rgbd_sync', name='rgbd_sync',
             namespace='rtabmap',
             # qos 2 = best effort: the ZED publishes images BEST_EFFORT
             # (video.best_effort_qos) so Wi-Fi viewers cannot stall it
             parameters=[{'approx_sync': True, 'queue_size': 10,
                          'qos': 2, 'qos_camera_info': 2}],
             remappings=[('rgb/image', f'{ZED}/rgb/color/rect/image'),
                         ('depth/image', f'{ZED}/depth/depth_registered'),
                         ('rgb/camera_info', f'{ZED}/rgb/color/rect/camera_info'),
                         ('rgbd_image', '/rtabmap/rgbd_image')],
             output='screen'),

        OpaqueFunction(function=_rtabmap),

        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='zed_scan',
             parameters=[{
                 # scan plane at the camera (level, 0.673 m up) so RViz and
                 # RTAB-Map see it where the ZED is; heights are relative to it
                 'target_frame': 'zed2i_camera_center',
                 'transform_tolerance': 0.05,
                 'min_height': 0.25 - ZED_HEIGHT,  # 0.25 m above the ground ...
                 'max_height': 0.90 - ZED_HEIGHT,  # ... up to 0.90 m
                 'angle_min': -0.96,        # +-55 deg: the ZED's view
                 'angle_max': 0.96,
                 'angle_increment': 0.0058,
                 'scan_time': 0.1,
                 'range_min': 0.3,
                 'range_max': 8.0,
                 'use_inf': True,
             }],
             remappings=[('cloud_in', f'{ZED}/point_cloud/cloud_registered'),
                         ('scan', '/scan')],
             output='screen'),
    ])
