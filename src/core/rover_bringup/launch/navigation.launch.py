"""Nav2, trimmed to the servers this rover actually uses.

Runs entirely in the odom frame: FAST-LIO supplies the pose, so there is no
map frame and nothing to wait for before the lifecycle can activate.

WHY THIS DOES NOT JUST INCLUDE nav2_bringup/navigation_launch.py
----------------------------------------------------------------
That launch file starts ten managed servers and puts all ten in the lifecycle
manager's node_names. Three of them - route_server, waypoint_follower and
docking_server - are never used by this stack (mission_bt drives
NavigateToPose directly), yet they cost ~31% of a CPU core between them and,
more seriously, each one is another chance for activation to fail.

That is not hypothetical. On 2026-09-09, launched onto a loaded machine,
waypoint_follower hung during construction: its services appeared in the ROS
graph but its executor never spun, so `waypoint_follower/get_state` never
answered. The lifecycle manager blocks on each node in turn, so it sat in
"Waiting for service waypoint_follower/get_state..." forever and NOTHING
activated - no planner, no controller, no costmaps. Relaunching the same
config onto a quiet machine activated first time, which makes it a startup
race, not a misconfiguration, and therefore something that can happen on the
day.

Under ARCh rule 12.5.2 no one may touch a control after the rover's first
motion, so an unactivated Nav2 is an unrecoverable run. Removing the three
unused servers removes three of the ten ways for that race to bite, and
respawn=True lets the remaining ones come back if they die outright.
"""
import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch.substitution import Substitution
from launch_ros.actions import Node, SetParameter
from nav2_common.launch import RewrittenYaml
import yaml


class BtXmlFromParams(Substitution):
    """Absolute path of the behaviour tree NAMED IN the params file.

    Each Nav2 params file (nav2_params_ground / _terrain / _zed) names its own
    tree as "$(find-pkg-share <pkg>)/<path>". nav2 does not expand that, so it
    is resolved here. (This used to be hard-wired to
    navigate_to_pose_terrain.xml, so the ZED stack never got its own tree.)
    """

    def __init__(self, params_file, fallback):
        super().__init__()
        self._params_file = params_file
        self._fallback = fallback

    def describe(self):
        return 'BtXmlFromParams'

    def perform(self, context):
        try:
            with open(self._params_file.perform(context)) as f:
                d = yaml.safe_load(f)
            bt = d['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']
        except (OSError, KeyError, TypeError):
            return self._fallback
        m = re.match(r'\$\(find-pkg-share\s+([\w-]+)\)(.*)', bt)
        return os.path.join(get_package_share_directory(m.group(1)), m.group(2).lstrip('/')) \
            if m else bt


def generate_launch_description():
    bringup_share = get_package_share_directory('rover_bringup')
    # The PRIMARY stack (ScanContext + FAST-LIO + ground segmentation). The other
    # two: nav2_params_terrain.yaml (FAST-LIO + FastDEM), nav2_params_zed.yaml.
    default_params = os.path.join(bringup_share, 'config', 'nav2_params_ground.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')

    # Servers this stack uses, in the order the lifecycle manager brings them
    # up. Costmaps are owned by planner_server/controller_server and are not
    # listed separately.
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    # tf must be relative so a namespace could be prepended later.
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # bt_navigator needs an ABSOLUTE path to the behaviour tree; the params
    # file names it as "$(find-pkg-share ...)/..." (see BtXmlFromParams).
    bt_xml = BtXmlFromParams(params_file, os.path.join(
        bringup_share, 'behavior_trees', 'navigate_to_pose_terrain.xml'))
    # use_sim_time is REWRITTEN here, not merely SetParameter'd. The params files
    # hardcode `use_sim_time` in every node, and the precedence of a
    # SetParameter against a value already present in a --params-file is
    # fragile. Rewriting the YAML before it is loaded removes the ambiguity:
    # on the real rover nothing publishes /clock, and a node that waits for one
    # simply never ticks - silently.
    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={
            'default_nav_to_pose_bt_xml': bt_xml,
            'use_sim_time': use_sim_time,
        },
        convert_types=True)

    def server(package, executable, name, extra_remaps=()):
        return Node(
            package=package, executable=executable, name=name,
            output='screen',
            respawn=True, respawn_delay=2.0,
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + list(extra_remaps))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('autostart', default_value='true'),

        GroupAction([
            SetParameter('use_sim_time', use_sim_time),

            # controller_server publishes on cmd_vel; the chain is
            #   controller_server / behavior_server -> /cmd_vel_ctrl
            #   velocity_smoother                   -> /cmd_vel_nav
            #   twist_mux (priority 10)             -> the drivetrain
            # all geometry_msgs/Twist.
            # No collision_monitor: obstacle avoidance is the costmaps' job, and
            # the monitor's stop/slow polygons were removed by design. The
            # smoother belongs to nav2 and shapes only nav2's output; twist_mux
            # is downstream of it, so a human input overrides autonomy outright.
            server('nav2_controller', 'controller_server', 'controller_server',
                   [('cmd_vel', 'cmd_vel_ctrl')]),
            server('nav2_smoother', 'smoother_server', 'smoother_server'),
            server('nav2_planner', 'planner_server', 'planner_server'),
            server('nav2_behaviors', 'behavior_server', 'behavior_server',
                   [('cmd_vel', 'cmd_vel_ctrl')]),
            server('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
            # Reads the controller/behaviour output, not the mux: nav2 smooths
            # and gates its OWN commands only.
            server('nav2_velocity_smoother', 'velocity_smoother',
                   'velocity_smoother', [('cmd_vel', 'cmd_vel_ctrl'),
                                         ('cmd_vel_smoothed', 'cmd_vel_nav')]),

            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation', output='screen',
                 arguments=['--ros-args', '--log-level', log_level],
                 parameters=[{'autostart': LaunchConfiguration('autostart')},
                             {'node_names': lifecycle_nodes},
                             # 4 s (default) without a heartbeat and the manager
                             # shut ALL of Nav2 down mid-goal when behavior_server
                             # stalled (2026-10-01); reconnect a respawned server.
                             {'bond_timeout': 10.0,
                              'attempt_respawn_reconnection': True,
                              'bond_respawn_max_duration': 15.0}]),
        ]),
    ])
