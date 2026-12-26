"""AprilTag detection + arena alignment (ARCh Task 12, rule 12.4.3).

Two nodes:
  apriltag_ros/apriltag_node   image -> tag detections, and tag poses into TF
  apriltag_localizer           detections + the schematic -> arena frame

Publishes exactly one transform edge, arena -> <world_frame>. Nothing else
writes it; see the localiser's docstring for why that discipline matters.

    ros2 launch rover_bringup apriltag.launch.py \
        tags_file:=$(ros2 pkg prefix arch_missions)/share/arch_missions/config/arena_tags.yaml

Prerequisite:
    sudo apt install ros-jazzy-apriltag-ros

LOOP CLOSURE IS ON (the default everywhere, Task 12 included): use
world_frame:=map. SC-PGO owns map -> odom and the tags publish arena -> map on
top of it, so loop closure keeps the map consistent and the tags keep it tied
to the arena. world_frame:=odom only with loop_closure:=false - publishing
arena -> odom while SC-PGO owns map -> odom gives odom two parents, which is
invalid.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('rover_bringup')
    # Fixed frame is 'arena', which is the point: the rover and the sensor data
    # are drawn in the ORGANISERS' coordinates, so a bad alignment is visible
    # as the rover sitting in the wrong place relative to the tag layout
    # markers, rather than having to be read out of a log.
    rviz_cfg = os.path.join(bringup, 'rviz', 'apriltag_arena.rviz')

    sim = LaunchConfiguration('sim')
    use_sim_time = LaunchConfiguration('use_sim_time')

    def if_sim(sim_value, real_value):
        return PythonExpression(["'", sim_value, "' if '", sim, "' == 'true' else '", real_value, "'"])

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='false',
            description='true: Gazebo camera topics + the optical-frame restamp, sim time. '
                        'false: the real ZED 2i (zed-ros2-wrapper), wall time.'),
        DeclareLaunchArgument('use_sim_time', default_value=sim),
        DeclareLaunchArgument(
            'tags_file',
            description='REQUIRED: the tag layout of the arena, from the competition '
                        'package (ARCh: arch_missions/config/arena_tags.yaml).'),
        DeclareLaunchArgument(
            'world_frame', default_value='map',
            description='Parent of the published transform: odom with '
                        'SC-PGO off, map with it on.'),
        DeclareLaunchArgument(
            'mode', default_value='continuous',
            description='"startup" aligns once before first motion (removes '
                        'placement error). "continuous" also removes drift.'),
        # Real: zed-ros2-wrapper stamps the image with the optical frame, which
        # is what apriltag_ros attaches its optical-convention tag poses to.
        # Sim: the RESTAMPED topics - the simulated image is stamped with an
        # X-forward frame; see optical_frame_restamp.py for the 90-degree
        # failure that causes.
        DeclareLaunchArgument('image_topic', default_value=if_sim(
            '/sim/zed2i/optical/image_rect', '/zed2i/zed_node/rgb/color/rect/image')),
        DeclareLaunchArgument('camera_info_topic', default_value=if_sim(
            '/sim/zed2i/optical/camera_info', '/zed2i/zed_node/rgb/color/rect/camera_info')),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Open an RViz view in the arena frame. Use with '
                        'rviz:=false on the main bringup to avoid two RViz.'),
        DeclareLaunchArgument(
            'overlay', default_value='true',
            description='Annotated debug image /apriltag/image_annotated (CPU-heavy).'),
        DeclareLaunchArgument(
            'restamp', default_value=sim,
            description='Sim only (default = sim). The real zed-ros2-wrapper '
                        'already stamps the optical frame.'),

        Node(
            package='rover_simulation', executable='optical_frame_restamp.py',
            name='optical_frame_restamp', output='screen',
            condition=IfCondition(LaunchConfiguration('restamp')),
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        Node(
            package='apriltag_ros', executable='apriltag_node',
            name='apriltag_node', output='screen',
            remappings=[
                ('image_rect', LaunchConfiguration('image_topic')),
                ('camera_info', LaunchConfiguration('camera_info_topic')),
            ],
            # Family, tag size and detector settings all come from
            # arena_tags.yaml, which the arena generator writes. The size in
            # particular used to be duplicated here, and a tag size that
            # disagrees between the detector and the localiser scales every
            # measured distance without ever looking like an error.
            parameters=[
                LaunchConfiguration('tags_file'),
                {'use_sim_time': use_sim_time},
            ],
        ),

        # Annotated image for eyeballing detections: quad outline, corner-0
        # marker so orientation is visible, and the tag id.
        #   ros2 run rqt_image_view rqt_image_view /apriltag/image_annotated
        Node(
            package='rover_exploration', executable='apriltag_overlay.py',
            name='apriltag_overlay', output='screen',
            condition=IfCondition(LaunchConfiguration('overlay')),
            parameters=[{'use_sim_time': use_sim_time,
                         'image_topic': LaunchConfiguration('image_topic')}],
        ),

        Node(
            package='rover_exploration', executable='apriltag_localizer.py',
            name='apriltag_localizer', output='screen',
            parameters=[
                LaunchConfiguration('tags_file'),
                {'use_sim_time': use_sim_time,
                 'world_frame': LaunchConfiguration('world_frame'),
                 'mode': LaunchConfiguration('mode')},
            ],
            remappings=[('/detections', '/detections')],
        ),

        Node(package='rviz2', executable='rviz2', name='rviz_arena',
             arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('rviz')),
             output='screen'),
    ])
