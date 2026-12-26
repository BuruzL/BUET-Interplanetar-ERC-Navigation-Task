"""Foxglove: watch the rover live (map, robot, costmaps, plans, cameras, missions).
Started by real_bringup and sim_bringup (foxglove:=true, the default), or alone:

    ros2 launch rover_bringup foxglove.launch.py              # real rover
    ros2 launch rover_bringup foxglove.launch.py sim:=true    # simulation

Then in Foxglove (desktop app or app.foxglove.dev):
    Open connection -> Foxglove WebSocket -> ws://<jetson-ip>:8765  (sim: ws://localhost:8765)
    Layout -> Import from file -> one of
        rover_bringup/foxglove/rover_drive_layout.json        general driving: Nav2 goals, ArUco
        rover_bringup/foxglove/sim_mapping_layout.json        simulation: every topic raw
        <competition package>/foxglove/*_layout.json          mission layouts, e.g.
            arch_missions/foxglove/ARCh_site_prep_layout.json
            arch_missions/foxglove/ARCh_task12_layout.json
    No RViz on the real rover: these layouts are the view.

Why a bridge rather than RViz over DDS: the laptop is NOT a DDS participant.
foxglove_bridge subscribes on the Jetson and sends over one WebSocket; when
Wi-Fi is slower than the data it DROPS for that client (send_buffer_limit)
instead of back-pressuring the rover's publishers.

ALWAYS (real and sim) - only these reach the client (topic_whitelist):
    /tf, /tf_static, /robot_description, /goal_pose     frames, robot model, goal echo
    /navigate_to_pose/_action/feedback                  distance remaining, ETA, recoveries
    /scan, Nav2 costmaps + footprint, /plan, /local_plan
    /aruco/target_pose, /aruco/follow_goal, /aruco_follower/status, /foxglove/tag_view/compressed
    /cube_detector/cubes|status, /apriltag_localizer/status|tag_layout, /mission/status
    /foxglove/*  lazy, rate-limited copies (lazy_throttle.py: subscribed only
                 while a Foxglove panel shows them, raw bytes, best effort):
        /foxglove/lidar/map        SC-PGO map             <= 0.5 Hz
        /foxglove/obstacles        ground-seg obstacles   <= 2 Hz
        /foxglove/lidar/scan       FAST-LIO scan          <= 2 Hz
        /foxglove/dense_map        coloured dense map     <= 0.2 Hz
        /foxglove/path, /foxglove/pgo_path                <= 1 Hz
        /foxglove/camera/compressed  ZED 2i JPEG          <= 2 Hz
SIMULATION ADDS (sim:=true; local, no Wi-Fi to protect): /clock and the raw
topics (/dense_map, /cloud_registered, ground segmentation, paths, ZED image),
bridge bound to localhost, and a JPEG republisher for the Gazebo camera (the
real ZED wrapper publishes .../image/compressed itself). The /foxglove/* names
are the same on both, so a mission layout rehearsed in sim works on the rover.

The client may PUBLISH exactly one topic: /goal_pose (3D panel -> "Publish
pose"), which bt_navigator takes as a NavigateToPose goal. Nothing else -
no velocities, no services, no parameters.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# input|output|max_hz|type - identical on the real rover and in simulation
THROTTLED = [
    '/aft_pgo_map|/foxglove/lidar/map|0.5|sensor_msgs/msg/PointCloud2',
    '/ground_segmentation/obstacle_points_masked|/foxglove/obstacles|2.0|sensor_msgs/msg/PointCloud2',
    '/cloud_registered|/foxglove/lidar/scan|2.0|sensor_msgs/msg/PointCloud2',
    '/dense_map|/foxglove/dense_map|0.2|sensor_msgs/msg/PointCloud2',       # site prep colour map
    '/path|/foxglove/path|1.0|nav_msgs/msg/Path',                          # grows all run
    '/aft_pgo_path|/foxglove/pgo_path|1.0|nav_msgs/msg/Path',
    '/zed2i/zed_node/rgb/color/rect/image/compressed|/foxglove/camera/compressed|2.0|'
    'sensor_msgs/msg/CompressedImage',
]

WHITELIST = [
    '^/tf$', '^/tf_static$', '^/robot_description$', '^/goal_pose$',
    '^/navigate_to_pose/_action/feedback$',
    '^/scan$',                                      # laser scan (pointcloud_to_laserscan)
    '^/(global|local)_costmap/costmap(_updates)?$',
    '^/local_costmap/published_footprint$',
    '^/plan$', '^/local_plan$',
    '^/aruco/target_pose$', '^/aruco/follow_goal$', '^/aruco_follower/status$',
    '^/foxglove/tag_view/compressed$',              # tag detector view
    '^/cube_detector/(cubes|status)$',              # cube anchors
    '^/apriltag_localizer/(status|tag_layout)$',    # Task 12 arena alignment
    '^/mission/status$',                            # mission phase, activities, score
    '^/foxglove/.*$',                               # the throttled copies above
]

SIM_WHITELIST = [
    '^/clock$', '^/dense_map$', '^/cloud_registered$',
    '^/ground_segmentation/(ground_points|obstacle_points_masked)$',
    '^/path$', '^/aft_pgo_path$',
    '^/zed2i/zed_node/rgb/color/rect/image$',
]


def _bridge(context):
    sim = LaunchConfiguration('sim').perform(context) == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    nodes = [
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             parameters=[{
                 'port': int(LaunchConfiguration('port').perform(context)),
                 'address': '127.0.0.1' if sim else '0.0.0.0',
                 'send_buffer_limit': int(LaunchConfiguration('send_buffer_limit').perform(context)),
                 'use_sim_time': use_sim_time,
                 'max_qos_depth': 1,                 # newest message only: live view
                 'num_threads': 2,
                 'topic_whitelist': WHITELIST + (SIM_WHITELIST if sim else []),
                 # publish ONLY a Nav2 goal; assets = URDF meshes for the robot model
                 'capabilities': ['clientPublish', 'assets', 'connectionGraph']
                                 + (['time'] if sim else []),
                 'client_topic_whitelist': ['^/goal_pose$'],
                 'include_hidden': True,     # action feedback topics are "hidden"
                                             # (/_action/); the whitelist still rules
                 'sysinfo': False,
             }],
             output='screen'),
        Node(package='rover_bringup', executable='lazy_throttle.py', name='foxglove_throttle',
             parameters=[{'topics': THROTTLED, 'use_sim_time': use_sim_time}],
             output='screen'),
    ]
    if sim:
        # the real ZED wrapper publishes .../image/compressed; Gazebo only raw
        nodes.append(Node(
            package='image_transport', executable='republish', name='zed_compress',
            arguments=['raw', 'compressed'],
            remappings=[('in', '/zed2i/zed_node/rgb/color/rect/image'),
                        ('out/compressed', '/zed2i/zed_node/rgb/color/rect/image/compressed')],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'))
    return nodes


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='true: simulation (localhost, raw topics too, /clock).'),
        DeclareLaunchArgument('use_sim_time', default_value=sim),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument(
            'send_buffer_limit', default_value='5000000',
            description='Bytes queued per client before the bridge drops messages for it.'),
        OpaqueFunction(function=_bridge),
    ])
