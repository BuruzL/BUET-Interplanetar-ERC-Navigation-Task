"""Tag tracking / following: AprilTag 36h11, follow tag 4, stop with a 0.4 m gap
between the rover's FRONT and the tag. Started by the bringups with aruco:=true.

    ros2 launch rover_bringup aruco.launch.py              # real rover: ZED 2i + Nav2 running
    ros2 launch rover_bringup aruco.launch.py sim:=true    # simulation: sim_bringup running

REAL ROVER (sim:=false)
  aruco_opencv::ArucoTrackerAutostart  LOADED INTO THE ZED's OWN CONTAINER
      (/zed2i/zed_container) with intra-process comms: the image reaches the
      detector as a pointer, not a ~1.2 MB DDS copy 15 times a second.
      -> /aruco_detections (marker id + pose, camera frame), TF marker_<id>
      Marker dictionary / size: config/aruco.yaml (SET marker_size to your markers).

SIMULATION (sim:=true) - test it in world:=arch_indoor, which has tags 0-7
  optical_frame_restamp.py   the gz image re-stamped with the optical frame
                             -> /sim/zed2i/optical/{image_rect,camera_info}
                             (restamp:=false if apriltag.launch.py already runs it)
  detector (detector:=auto picks the first one installed):
    aruco_opencv   aruco_opencv::ArucoTracker as its own node (no ZED container)
                   -> /aruco_detections, TF marker_<id>
    apriltag_ros   apriltag_node 'aruco_apriltag' -> /aruco/apriltag_detections,
                   TF aruco_tag_<id>
  config/aruco_sim.yaml (the arena's tag sizes)

BOTH
  aruco_follower.py
      -> /aruco/target_pose (tag in map), /aruco/follow_goal, /aruco_follower/status
      following ON from start (follow:=false = tracking only); switch:
      ros2 service call /aruco_follower/enable std_srvs/srv/SetBool "{data: false}"
"""
import os

from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def _installed(pkg):
    try:
        get_package_share_directory(pkg)
        return True
    except PackageNotFoundError:
        return False


def _follower(use_sim_time, source, topic, lost_timeout=None):
    params = {
        'use_sim_time': use_sim_time,
        'source': source,
        'detections_topic': topic,
        'marker_id': ParameterValue(LaunchConfiguration('marker_id'), value_type=int),
        'follow_distance': ParameterValue(LaunchConfiguration('follow_distance'),
                                          value_type=float),
        'enabled': ParameterValue(LaunchConfiguration('follow'), value_type=bool),
        'global_frame': LaunchConfiguration('global_frame'),
    }
    if lost_timeout is not None:
        params['lost_timeout'] = lost_timeout
    return Node(package='rover_bringup', executable='aruco_follower.py',
                name='aruco_follower', parameters=[params], output='screen')


def _detector(context):
    share = get_package_share_directory('rover_bringup')
    sim = LaunchConfiguration('sim').perform(context) == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'

    if not sim:
        cfg = os.path.join(share, 'config', 'aruco.yaml')
        return [
            LoadComposableNodes(
                target_container=LaunchConfiguration('container'),
                composable_node_descriptions=[ComposableNode(
                    package='aruco_opencv', plugin='aruco_opencv::ArucoTrackerAutostart',
                    name='aruco_tracker', parameters=[cfg],
                    extra_arguments=[{'use_intra_process_comms': True}])]),
            # small JPEG of the annotated detector image for Foxglove (lazy)
            Node(package='rover_bringup', executable='tag_view.py', name='tag_view',
                 output='screen'),
            _follower(use_sim_time, 'aruco_opencv', '/aruco_detections'),
        ]

    cfg = os.path.join(share, 'config', 'aruco_sim.yaml')
    want = LaunchConfiguration('detector').perform(context)
    if want == 'auto':
        want = 'aruco_opencv' if (_installed('aruco_opencv')
                                  and _installed('aruco_opencv_msgs')) else 'apriltag_ros'
    if want == 'aruco_opencv':
        det = [Node(package='aruco_opencv', executable='aruco_tracker_autostart',
                    name='aruco_tracker', parameters=[cfg, {'use_sim_time': use_sim_time}],
                    output='screen'),
               Node(package='rover_bringup', executable='tag_view.py', name='tag_view',
                    parameters=[{'use_sim_time': use_sim_time}], output='screen')]
        source, topic = 'aruco_opencv', '/aruco_detections'
    else:
        det = [Node(package='apriltag_ros', executable='apriltag_node', name='aruco_apriltag',
                    remappings=[('image_rect', '/sim/zed2i/optical/image_rect'),
                                ('camera_info', '/sim/zed2i/optical/camera_info'),
                                ('detections', '/aruco/apriltag_detections')],
                    parameters=[cfg, {'use_sim_time': use_sim_time}],
                    output='screen')]
        source, topic = 'apriltag_ros', '/aruco/apriltag_detections'
    # the simulated camera runs at 2 Hz (rover.urdf.xacro): a longer lost timeout
    return [LogInfo(msg=f'\033[36m  -> tag detector: {source}\033[0m')] + det + [
        _follower(use_sim_time, source, topic, lost_timeout=3.0)]


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='false',
            description='true: Gazebo camera, standalone detector, sim time. '
                        'false: the real ZED 2i, detector inside the ZED container.'),
        DeclareLaunchArgument('use_sim_time', default_value=sim),
        DeclareLaunchArgument(
            'container', default_value='/zed2i/zed_container',
            description='Real rover: the ZED component container to load the detector into.'),
        DeclareLaunchArgument(
            'detector', default_value='auto', choices=['auto', 'aruco_opencv', 'apriltag_ros'],
            description='Simulation only. auto: aruco_opencv if installed (as on the real '
                        'rover), else apriltag_ros.'),
        DeclareLaunchArgument('marker_id', default_value='4',
                              description='Tag to follow (AprilTag 36h11 id 4); '
                                          '-1 = the nearest one seen.'),
        DeclareLaunchArgument('follow_distance', default_value='0.4',
                              description='[m] gap between the rover FRONT and the tag.'),
        DeclareLaunchArgument('follow', default_value='true',
                              description='Following ON at start (default). follow:=false = '
                                          'tracking only; switch with the ~/enable service.'),
        DeclareLaunchArgument('global_frame', default_value='map',
                              description='Frame of the tag pose and the Nav2 goals.'),
        DeclareLaunchArgument('restamp', default_value=sim,
                              description='Simulation only: start optical_frame_restamp.py '
                                          '(false if apriltag.launch.py already runs it).'),

        Node(package='rover_simulation', executable='optical_frame_restamp.py',
             name='optical_frame_restamp_aruco', output='screen',
             condition=IfCondition(LaunchConfiguration('restamp')),
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                         value_type=bool)}]),

        OpaqueFunction(function=_detector),
    ])
