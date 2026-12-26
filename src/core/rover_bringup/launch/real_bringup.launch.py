"""REAL rover bringup: the full autonomy stack on the actual drivetrain.

NAVIGATION: one switch, three stacks
  1. PRIMARY (the default, so nav can be left out)
    ros2 launch rover_bringup real_bringup.launch.py nav:=gseg
        # FAST-LIO2 (odom) + ScanContext / SC-PGO (map -> odom)
        # + GSeg3D ground segmentation -> Nav2 ground consistency layer
  2. ZED 2i only, no lidar
    ros2 launch rover_bringup real_bringup.launch.py nav:=zed
        # ZED 2i tracking (odom) + RTAB-Map (map -> odom) -> Nav2 (nav2_params_zed.yaml)
  3. FastDEM elevation map
    ros2 launch rover_bringup real_bringup.launch.py nav:=fdem
        # FAST-LIO2 (odom) + ScanContext / SC-PGO + FastDEM elevation map
        # -> Nav2 rover_terrain_layer (nav2_params_terrain.yaml)

OTHER SWITCHES
    ros2 launch rover_bringup real_bringup.launch.py zed:=true     # + ZED 2i camera (lidar stacks)
    ros2 launch rover_bringup real_bringup.launch.py can_interface:=can1
    ros2 launch rover_bringup real_bringup.launch.py navigation:=false   # mapping only
    ros2 launch rover_bringup real_bringup.launch.py gui:=false          # headless
    ros2 launch rover_bringup real_bringup.launch.py foxglove:=false     # no Foxglove bridge
    ros2 launch rover_bringup real_bringup.launch.py use_mock_hardware:=true
        # no CAN adapter: real controllers, GUI and TF on mock_components

Every autonomy stage is its own launch file in this package, started in
dependency order; the drivetrain sits underneath them behind ros2_control, so
nothing above the hardware interface knows or cares what drives the wheels.

    1. drivetrain     drivetrain.launch.py: controller_manager +
                      steadywin_hardware over CAN, swerve_drive_controller
                      (ACTIVE), manual_steer / wheel_velocity (inactive),
                      twist_mux; then wheel_control_gui (ros2_control backend)
    2. localization   FAST-LIO2 + EKF (wheels, IMU)  -> odom -> base_footprint
    3. loop_closure   SC-PGO                         -> map -> odom
    4. mapping        FastDEM                        -> slope/step/roughness
    5. navigation     Nav2 + rover_terrain_layer     -> costmaps and planning

SENSORS AND TIME
----------------
  * use_sim_time is FALSE. There is no /clock; everything runs on wall time.
  * The sensors ARE started here (lidar:=true, zed:=true): the Livox driver
    (ws_livox, msg_MID360_launch.py) at 0 s and the ZED 2i (ws_zed,
    zed_camera.launch.py, its own TF and URDF OFF - this URDF owns the
    zed2i_* frames and FAST-LIO / the EKF own odom) at 2 s. lidar:=false if
    you run the Livox driver yourself.
  * system_monitor.py (monitor:=true) prints a start-up banner with the
    essential parameters, "LIVOX CONNECTED" / "ZED 2i STARTED" / ... as each
    subsystem comes up, every ERROR/WARN from any node with a hint, and a
    status table every 15 s.
  * The steering zero is the one stored in the drivers by Set Home (0xB1),
    exactly as the standalone wheel_control_gui trusts it. Set Home in the GUI
    (ros2_control mode calls the hardware's capture_zero) after aligning the
    wheels. zero_on_activate:=true instead takes wherever the wheels point at
    start-up as 0 rad, in software only.

BEFORE THE FIRST RUN
--------------------
    sudo ip link set can0 type can bitrate 1000000
    sudo ip link set can0 up

bring_up_can:=true does that for you, but it needs CAP_NET_ADMIN. Narrower
than running the stack as root:

    sudo setcap cap_net_admin+ep $(which ip)

For a UART/serial adapter, present it as a kernel device first so one code
path serves both:

    sudo slcand -o -s8 /dev/ttyTHS0 can0 && sudo ip link set can0 up
"""
import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction, SetLaunchConfiguration, Shutdown,
                            IncludeLaunchDescription, RegisterEventHandler,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import PythonExpression
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _livox_host_ip():
    try:
        import json
        cfg = os.path.join(get_package_share_directory('livox_ros_driver2'), 'config',
                           'MID360_config.json')
        with open(cfg) as f:
            return json.load(f)['MID360']['host_net_info']['point_data_ip']
    except Exception:  # noqa: BLE001
        return '192.168.1.2'


# Processes of THIS stack. If any still runs when real_bringup starts, it is a
# leftover of an earlier launch (killed terminal, crashed launch, a second
# launch in another terminal). 2026-10-01: an orphaned livox_ros_driver2_node
# kept the Mid-360's UDP ports, every later launch's driver got no data and
# segfaulted after ~85 s - "the lidar goes off, ground segmentation fails".
STALE_EXES = {'livox_ros_driver2_node', 'fastlio_mapping', 'alaserPGO', 'ros2_control_node',
              'component_container_isolated', 'ground_segmentation_ros2_node',
              'controller_server', 'planner_server', 'smoother_server', 'behavior_server',
              'bt_navigator', 'velocity_smoother', 'lifecycle_manager', 'twist_mux',
              'robot_state_publisher', 'foxglove_bridge', 'octomap_server_node', 'mission_bt'}
STALE_SCRIPTS = {'system_monitor.py', 'sensor_gate.py', 'lazy_throttle.py', 'map_saver_3d.py',
                 'cloud_downsample.py', 'odom_relay.py', 'suspension_state_publisher.py',
                 'frontier_explorer.py', 'body_mask.py', 'tag_view.py', 'aruco_follower.py',
                 'dense_map.py'}


def _stale_stack():
    me = os.getpid()
    found = []
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            argv = [a.decode(errors='replace')
                    for a in open(f'/proc/{d}/cmdline', 'rb').read().split(b'\0') if a]
        except OSError:
            continue
        if not argv:
            continue
        exe = os.path.basename(argv[0])
        names = {exe} | {os.path.basename(a) for a in argv[1:3]}
        is_launch = ('ros2' in names and 'launch' in argv and 'rover_bringup' in argv)
        is_gui = any(a.endswith('main.py') for a in argv[:3]) and 'ros2_control' in argv
        if names & STALE_EXES or names & STALE_SCRIPTS or is_launch or is_gui:
            found.append((int(d), ' '.join(argv)[:90]))
    return found


def _clean_stale(context):
    if LaunchConfiguration('clean_stale').perform(context) != 'true':
        return []
    stale = _stale_stack()
    if not stale:
        return []
    print('\033[33m  ⚠ leftovers of an earlier launch are still running - stopping them first '
          '(they would hold the lidar ports / CAN / node names):\033[0m', flush=True)
    for pid, cmd in stale:
        print(f'      pid {pid}: {cmd}', flush=True)
    import signal as _sig
    for sig, wait in ((_sig.SIGINT, 8.0), (_sig.SIGKILL, 2.0)):
        for pid, _ in stale:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        t = time.time()
        while time.time() - t < wait and any(os.path.exists(f'/proc/{p}') for p, _ in stale):
            time.sleep(0.2)
    left = [p for p, _ in stale if os.path.exists(f'/proc/{p}')]
    print(('\033[31m  ✘ still running: %s\033[0m' % left) if left else
          f'\033[32m  ✔ stopped {len(stale)} leftover process(es)\033[0m', flush=True)
    return []


def generate_launch_description():
    bringup_share = get_package_share_directory('rover_bringup')
    control_share = get_package_share_directory('rover_control')
    controllers = os.path.join(bringup_share, 'config', 'swerve_controllers.yaml')
    twist_mux_cfg = os.path.join(control_share, 'config', 'twist_mux.yaml')
    default_rviz = os.path.join(bringup_share, 'rviz', 'terrain_verification.rviz')

    can_interface = LaunchConfiguration('can_interface')
    # Wall time on the robot. Nothing publishes /clock, and a node left waiting
    # for one simply never ticks.
    use_sim_time = {'use_sim_time': False}

    def stage(name, extra=None):
        args = {'use_sim_time': 'false'}
        if extra:
            args.update(extra)
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(bringup_share, 'launch', name)]),
            launch_arguments=args.items())

    # ---- 1. drivetrain: ros2_control + twist_mux (drivetrain.launch.py) -------
    drivetrain = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(bringup_share, 'launch', 'drivetrain.launch.py')]),
        launch_arguments={
            'can_interface': can_interface,
            'bitrate': LaunchConfiguration('bitrate'),
            'bring_up_can': LaunchConfiguration('bring_up_can'),
            'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
            'zero_on_activate': LaunchConfiguration('zero_on_activate'),
            'stop_wheel_control': LaunchConfiguration('stop_wheel_control'),
        }.items())

    # robot_localization EKF - the SAME filter and tuning as the simulation.
    # It owns odom -> base_footprint and publishes /odometry/local for Nav2,
    # fusing FAST-LIO's pose (/Odometry), the drive controller's wheel
    # odometry as velocity, and the Mid-360 IMU gyro. FAST-LIO's own TF is off
    # (tf_en: false in mid360.yaml) so there is exactly one publisher.
    # Only the wheel-odometry topic differs from simulation.
    # wheel_odometry:=false runs the same filter on FAST-LIO + gyro only
    # (ekf_lio_only.yaml), for when the drive encoders are not in the loop.
    ekf = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node_odom',
        parameters=[os.path.join(control_share, 'config', 'dual_ekf.yaml'),
                    {'odom0': '/swerve_drive_controller/odom'}, use_sim_time],
        remappings=[('odometry/filtered', 'odometry/local')],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('ekf'), "' == 'true' and '",
            LaunchConfiguration('wheel_odometry'), "' == 'true'"])),
        output='screen')

    ekf_lio_only = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node_odom',
        parameters=[os.path.join(control_share, 'config', 'ekf_lio_only.yaml'),
                    use_sim_time],
        remappings=[('odometry/filtered', 'odometry/local')],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('ekf'), "' == 'true' and '",
            LaunchConfiguration('wheel_odometry'), "' != 'true'"])),
        output='screen')

    # ekf:=false -- FAST-LIO only: it broadcasts odom -> base_footprint itself
    # (publish_tf below) and this relays its /Odometry to /odometry/local, the
    # topic Nav2 reads, so nothing downstream changes.
    odom_relay = Node(
        package='rover_bringup', executable='odom_relay.py', name='odom_relay',
        parameters=[{'input': '/Odometry', 'output': '/odometry/local'}, use_sim_time],
        condition=UnlessCondition(LaunchConfiguration('ekf')),
        output='screen')

    # wheel_control_gui in its ros2_control backend, ATTACHED to the drivetrain
    # started above (it does not launch its own). Same page as the standalone
    # GUI, plus the ROS 2 view: controllers, hardware, joints, cmd_vel flow.
    def _gui_port(context):
        # gui_port:=auto -> 8080 when it is free (the standalone
        # wheel-control.service, which normally holds it, has been stopped by
        # the drivetrain stage), otherwise 8081 so the two never collide.
        port = LaunchConfiguration('gui_port').perform(context)
        if port != 'auto':
            return port
        import socket
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(('0.0.0.0', 8080))
                return '8080'
            except OSError:
                return '8081'

    def _web_gui(context):
        if LaunchConfiguration('gui').perform(context) != 'true':
            return []
        port = _gui_port(context)
        return [LogInfo(msg=f'\033[36m  → ROS web GUI (ros2_control backend) on '
                            f'http://<jetson-ip>:{port}\033[0m'),
                Node(package='wheel_control_gui', executable='wheel_control_gui',
                     arguments=['--backend', 'ros2_control', '--attach', '--port', port],
                     output='screen')]

    # wheel_control_gui in its ros2_control backend, ATTACHED to the drivetrain
    # started above (it does not launch its own). Same page as the standalone
    # GUI, plus the ROS 2 view: controllers, hardware, joints, cmd_vel flow.
    web_gui = OpaqueFunction(function=_web_gui)

    # Foxglove bridge (ws://<jetson-ip>:8765): view-only, whitelisted topics,
    # heavy ones throttled - see foxglove.launch.py
    foxglove = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(bringup_share, 'launch', 'foxglove.launch.py')]),
        condition=IfCondition(LaunchConfiguration('foxglove')))

    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', default_rviz],
        parameters=[use_sim_time],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    # ---- sensors: Livox Mid-360 + ZED 2i (separate workspaces) ---------------
    # Guarded: if a driver workspace is not sourced, say so clearly and carry
    # on, instead of the launch dying with a bare "package not found".
    def sensor(pkg, launch_file, args, what, flag, want=lambda ctx: True):
        def fn(context):
            if (flag and LaunchConfiguration(flag).perform(context) != 'true') or not want(context):
                return []
            try:
                share = get_package_share_directory(pkg)
            except Exception:  # noqa: BLE001
                return [LogInfo(msg=f"\n\033[31m  ✘ {what}: package '{pkg}' not found - is its "
                                    f"workspace sourced? ({flag}:=false to skip)\033[0m\n")]
            return [LogInfo(msg=f"\033[36m  → starting {what}\033[0m"),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(share, *launch_file)),
                        launch_arguments=args.items())]
        return OpaqueFunction(function=fn)

    def mode_is(m):
        return lambda ctx: LaunchConfiguration('localization').perform(ctx) == m

    lidar_mode = IfCondition(PythonExpression(
        ["'", LaunchConfiguration('localization'), "' == 'lidar'"]))
    zed_mode = IfCondition(PythonExpression(
        ["'", LaunchConfiguration('localization'), "' == 'zed'"]))

    livox = sensor('livox_ros_driver2', ('launch_ROS2', 'msg_MID360_launch.py'), {},
                   'Livox Mid-360 driver', 'lidar', mode_is('lidar'))
    # nav:=gseg|fdem -> ZED is a CAMERA / DEPTH sensor only: positional
    # tracking OFF, no TF (odom / map belong to FAST-LIO, the EKF and SC-PGO),
    # no URDF (this URDF already has the zed2i_* frames).
    zed_camera = sensor('zed_wrapper', ('launch', 'zed_camera.launch.py'), {
        'camera_model': 'zed2i', 'camera_name': 'zed2i',
        'publish_urdf': 'false', 'publish_tf': 'false', 'publish_map_tf': 'false',
        'ros_params_override_path': [os.path.join(bringup_share, 'config', ''),
                                     LaunchConfiguration('zed_params')],
    }, 'ZED 2i camera (depth only, tracking OFF)', None,
        lambda ctx: mode_is('lidar')(ctx) and 'true' in (
            LaunchConfiguration('zed').perform(ctx), LaunchConfiguration('aruco').perform(ctx)))
    # nav:=zed -> ZED is the ODOMETRY source: tracking ON, the patched
    # wrapper publishes odom -> base_footprint (pos_tracking.base_frame in
    # zed2i_localization.yaml). Its map TF is OFF: RTAB-Map (zed_slam.launch.py)
    # owns map -> odom with 3-D mapping and loop closure.
    zed_loc = sensor('zed_wrapper', ('launch', 'zed_camera.launch.py'), {
        'camera_model': 'zed2i', 'camera_name': 'zed2i',
        'publish_urdf': 'false', 'publish_tf': 'true', 'publish_map_tf': 'false',
        'ros_params_override_path': os.path.join(bringup_share, 'config', 'zed2i_localization.yaml'),
    }, 'ZED 2i odometry (tracking ON, odom -> base_footprint; map from RTAB-Map)', None,
        mode_is('zed'))       # ZED navigation always needs the ZED, whatever zed:= says

    # ---- sensor gates: hold dependent stages until the sensor is really there
    lidar_gate = Node(
        package='rover_bringup', executable='sensor_gate.py', name='lidar_gate',
        parameters=[{
            'topic': '/livox/lidar', 'type': 'livox_ros_driver2/msg/CustomMsg',
            'label': 'Livox Mid-360', 'host_ip': _livox_host_ip(),
            'releases': 'FAST-LIO, SC-PGO, FastDEM and Nav2',
            'todo': 'lidar power (12 V), Ethernet cable to enP8p1s0, ping 192.168.1.117; '
                    'data starts on its own once it is connected',
            'alternative': 'or navigate with the ZED 2i instead: Ctrl+C, then '
                           'ros2 launch rover_bringup real_bringup.launch.py nav:=zed '
                           '(or: ros2 run rover_bringup rover_start)',
        }], condition=lidar_mode, output='screen', emulate_tty=True)

    zed_gate = Node(
        package='rover_bringup', executable='sensor_gate.py', name='zed_gate',
        parameters=[{
            'topic': '/zed2i/zed_node/odom', 'type': 'nav_msgs/msg/Odometry',
            'label': 'ZED 2i tracking', 'usb_vendor': '2b03',
            'releases': 'RTAB-Map SLAM and Nav2',
            'todo': 'ZED 2i on a USB3 port (lsusb | grep 2b03); '
                    '/usr/local/zed/tools/ZED_Diagnostic; zed_wrapper log above',
            'alternative': 'or use the lidar: nav:=gseg',
        }], condition=zed_mode, output='screen', emulate_tty=True)

    def after(gate_node, actions_fn):
        """Start actions only when the gate exits 0 (sensor present)."""
        def on_exit(event, context):
            if event.returncode == 0:
                return actions_fn()
            return [LogInfo(msg='\033[33m  ⚠ gate stopped before the sensor appeared - '
                                'dependent stages were NOT started\033[0m')]
        return RegisterEventHandler(OnProcessExit(target_action=gate_node, on_exit=on_exit))

    # ---- one readable status report for the whole stack --------------------
    monitor = Node(
        package='rover_bringup', executable='system_monitor.py', name='system_monitor',
        parameters=[{
            'lidar': ParameterValue(LaunchConfiguration('lidar'), value_type=bool),
            'zed': ParameterValue(PythonExpression([
                "'", LaunchConfiguration('zed'), "' == 'true' or '",
                LaunchConfiguration('localization'), "' == 'zed'"]), value_type=bool),
            'ekf': ParameterValue(LaunchConfiguration('ekf'), value_type=bool),
            'wheel_odometry': ParameterValue(LaunchConfiguration('wheel_odometry'), value_type=bool),
            'loop_closure': ParameterValue(LaunchConfiguration('loop_closure'), value_type=bool),
            'navigation': ParameterValue(LaunchConfiguration('navigation'), value_type=bool),
            'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool),
            'gui_port': ParameterValue(LaunchConfiguration('gui_port'), value_type=str),
            'use_mock_hardware': ParameterValue(LaunchConfiguration('use_mock_hardware'),
                                                value_type=bool),
            'can_interface': can_interface,
            'localization': LaunchConfiguration('localization'),
            'nav_stack': LaunchConfiguration('nav_stack'),
        }, use_sim_time],
        condition=IfCondition(LaunchConfiguration('monitor')),
        output='screen', emulate_tty=True)

    return LaunchDescription([
        # ---- navigation stack: the ONE mode switch ----
        # Everything below reads the two internal settings derived here;
        # they are not launch arguments of their own.
        DeclareLaunchArgument(
            'nav', default_value='gseg',
            choices=['gseg', 'zed', 'fdem'],
            description='gseg (primary): FAST-LIO2 + ScanContext (SC-PGO) + GSeg3D '
                        'ground segmentation + Nav2. zed: ZED 2i tracking + RTAB-Map + Nav2, '
                        'no lidar. fdem: FAST-LIO2 + ScanContext + FastDEM + Nav2.'),
        SetLaunchConfiguration('localization', PythonExpression(
            ["'zed' if '", LaunchConfiguration('nav'), "' == 'zed' else 'lidar'"])),
        SetLaunchConfiguration('nav_stack', PythonExpression(
            ["'terrain' if '", LaunchConfiguration('nav'), "' == 'fdem' else 'ground'"])),
        DeclareLaunchArgument(
            'clean_stale', default_value='true',
            description='Before starting, stop leftovers of an earlier launch (orphaned Livox '
                        'driver, controller_manager, Nav2, ...) that would block this one.'),
        OpaqueFunction(function=_clean_stale),

        # ---- hardware ----
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('bitrate', default_value='1000000'),
        DeclareLaunchArgument(
            'bring_up_can', default_value='true',
            description='Configure and raise the CAN link first. Needs '
                        'CAP_NET_ADMIN; harmless if already up.'),
        DeclareLaunchArgument(
            'use_mock_hardware', default_value='false',
            description='mock_components instead of CAN: exercises the '
                        'controllers, joint directions, TF and GUI with no '
                        'adapter attached. Commands are echoed back as state.'),
        DeclareLaunchArgument(
            'zero_on_activate', default_value='false',
            description='false: trust the zero stored in the drivers (Set Home / '
                        '0xB1), like the standalone GUI. true: take the steering '
                        'position at activation as zero, in software only.'),

        # ---- autonomy stages ----
        DeclareLaunchArgument(
            'loop_closure', default_value='true',
            description='SC-PGO for map->odom. Optional: everything else runs '
                        'in the odom frame.'),
        DeclareLaunchArgument(
            'navigation', default_value='true',
            description='Nav2. navigation:=false gives mapping and '
                        'localisation under manual control.'),
        DeclareLaunchArgument(
            'config_file', default_value='mid360.yaml',
            description='FAST-LIO tuning. mid360.yaml is the hardware one.'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Usually off on the robot; run RViz '
                                          'on the base station instead.'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'ekf', default_value='false',
            description='false (default): FAST-LIO only -- FAST-LIO publishes odom -> '
                        'base_footprint and /Odometry is relayed to /odometry/local for '
                        'Nav2. true: robot_localization EKF owns the TF.'),
        DeclareLaunchArgument(
            'wheel_odometry', default_value='true',
            description='Fuse the drive controller odometry in the EKF. false: '
                        'FAST-LIO pose + Mid-360 gyro only (ekf_lio_only.yaml).'),
        DeclareLaunchArgument(
            'gui_port', default_value='auto',
            description='auto: 8080 if free (wheel-control.service stopped), else 8081.'),
        DeclareLaunchArgument(
            'stop_wheel_control', default_value='true',
            description='Real hardware: stop wheel-control.service (owns can0) first.'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='Start the Livox Mid-360 driver here.'),
        DeclareLaunchArgument('zed', default_value='false',
                              description='Start the ZED 2i here (default false: the lidar '
                                          'stack does not use it). zed:=true starts it as a '
                                          'camera (lidar mode: tracking + depth off, 15 fps). '
                                          'nav:=zed always starts it.'),
        DeclareLaunchArgument(
            'zed_params', default_value='zed2i_camera_only.yaml',
            description='lidar mode: ZED parameter file in rover_bringup/config. '
                        'zed2i_camera_only.yaml (low compute) or zed2i_mapping.yaml '
                        '(full resolution, better depth - site_prep_mapping).'),
        DeclareLaunchArgument(
            'new_map', default_value='true',
            description='nav:=zed - start a fresh RTAB-Map map (false: continue '
                        '~/.ros/rtabmap_rover.db).'),
        DeclareLaunchArgument('monitor', default_value='true',
                              description='system_monitor: banner, status, all errors.'),
        DeclareLaunchArgument('aruco', default_value='false',
                              description='ArUco tracking (+ following on request) on the ZED '
                                          '2i - starts the ZED too. aruco.launch.py, '
                                          'config/aruco.yaml (set marker_size!).'),
        DeclareLaunchArgument('aruco_follow', default_value='true',
                              description='aruco:=true - follow the tag from the start (false: '
                                          'track only, enable with /aruco_follower/enable).'),
        DeclareLaunchArgument('map_saver', default_value='true',
                              description='Save this run\'s 3-D map to ~/rover_maps/<date_time>/ '
                                          '(false: a mission launch saves into its own run folder).'),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description='foxglove_bridge on ws://<jetson-ip>:8765 (view only).'),

        # ---- 0. monitor + sensors (mode-aware) ----
        monitor,
        livox,
        TimerAction(period=2.0, actions=[zed_camera, zed_loc]),

        # ---- 1. drivetrain (always) ----
        drivetrain,

        # The GUI is deliberately NOT chained behind the controller spawners
        # or the sensors: when something fails you still want the GUI and the
        # monitor, because they are what show the fault.
        TimerAction(period=4.0, actions=[web_gui]),
        TimerAction(period=4.0, actions=[foxglove]),
        # ArUco detector into the ZED container (needs the ZED up) + follower
        TimerAction(period=15.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(bringup_share, 'launch', 'aruco.launch.py')]),
            launch_arguments={'follow': LaunchConfiguration('aruco_follow')}.items(),
            condition=IfCondition(LaunchConfiguration('aruco')))]),

        # ---- 2-5. nav:=gseg|fdem -- gated on real lidar data ----
        # Nothing below starts until /livox/lidar delivers. Then, in order:
        # FAST-LIO (+ EKF / odom_relay), SC-PGO, FastDEM, Nav2. FAST-LIO
        # averages its first IMU samples: keep the rover STATIONARY.
        TimerAction(period=3.0, actions=[lidar_gate]),
        after(lidar_gate, lambda: [
            ekf, ekf_lio_only, odom_relay,
            stage('localization.launch.py',
                  {'config_file': LaunchConfiguration('config_file'),
                   # Python cloud_downsample only for FastDEM (nav:=fdem)
                   'downsample': PythonExpression([
                       "'true' if '", LaunchConfiguration('nav_stack'), "' == 'terrain' else 'false'"]),
                   'publish_tf': PythonExpression([
                       "'false' if '", LaunchConfiguration('ekf'), "' == 'true' else 'true'"])}),
            TimerAction(period=6.0, actions=[stage('loop_closure.launch.py')],
                        condition=IfCondition(LaunchConfiguration('loop_closure'))),
            # This run's 3-D map -> ~/rover_maps/<date_time>/map.pcd (+ trajectory),
            # saved on Ctrl+C and every 60 s: SC-PGO's loop-closed map, or FAST-LIO's
            # scans accumulated when loop closure is off.
            Node(package='rover_bringup', executable='map_saver_3d.py', name='map_saver_3d',
                 parameters=[{'map_topic': '/aft_pgo_map', 'path_topic': '/aft_pgo_path',
                              'mode': 'latest'}],
                 condition=IfCondition(PythonExpression([
                     "'", LaunchConfiguration('map_saver'), "' == 'true' and '",
                     LaunchConfiguration('loop_closure'), "' == 'true'"])), output='screen'),
            Node(package='rover_bringup', executable='map_saver_3d.py', name='map_saver_3d',
                 parameters=[{'map_topic': '/cloud_registered', 'path_topic': '/path',
                              'mode': 'accumulate', 'voxel': 0.10}],
                 condition=IfCondition(PythonExpression([
                     "'", LaunchConfiguration('map_saver'), "' == 'true' and '",
                     LaunchConfiguration('loop_closure'), "' == 'false'"])), output='screen'),
            # nav:=gseg plans in the MAP frame. Without SC-PGO
            # (loop_closure:=false) nothing publishes map -> odom, so hold it
            # at identity - planning then simply happens in odom coordinates.
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='map_to_odom_identity',
                 arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                 condition=IfCondition(PythonExpression([
                     "'", LaunchConfiguration('loop_closure'), "' == 'false' and '",
                     LaunchConfiguration('nav_stack'), "' == 'ground'"])),
                 output='screen'),
            # nav:=fdem: FastDEM, then Nav2 on its terrain layer
            TimerAction(period=10.0, actions=[stage('mapping.launch.py')],
                        condition=IfCondition(PythonExpression([
                            "'", LaunchConfiguration('nav_stack'), "' == 'terrain'"]))),
            # navigation last: the terrain layer needs FastDEM's layers
            TimerAction(period=16.0, actions=[stage('navigation.launch.py', {
                'params_file': os.path.join(bringup_share, 'config', 'nav2_params_terrain.yaml')})],
                        condition=IfCondition(PythonExpression([
                            "'", LaunchConfiguration('navigation'), "' == 'true' and '",
                            LaunchConfiguration('nav_stack'), "' == 'terrain'"]))),
            # nav:=gseg: no FastDEM; GSeg3D ground segmentation + Nav2
            # on the ground consistency layer (ground_navigation.launch.py)
            TimerAction(period=10.0, actions=[stage('ground_navigation.launch.py')],
                        condition=IfCondition(PythonExpression([
                            "'", LaunchConfiguration('navigation'), "' == 'true' and '",
                            LaunchConfiguration('nav_stack'), "' == 'ground'"]))),
        ]),

        # ---- 2'. nav:=zed -- gated on ZED odometry ----
        # No FAST-LIO / SC-PGO / FastDEM. ZED odometry (odom -> base_footprint)
        # + RTAB-Map (loop closure, map -> odom, 2-D /map from the scan, 3-D
        # model /rtabmap/cloud_map via map_assembler) +
        # pointcloud_to_laserscan (/scan); then Nav2 on nav2_params_zed.yaml
        # (forward-only, recoveries that never move the rover).
        TimerAction(period=3.0, actions=[zed_gate]),
        after(zed_gate, lambda: [
            stage('zed_slam.launch.py', {'new_map': LaunchConfiguration('new_map')}),
            TimerAction(period=8.0, actions=[stage('navigation.launch.py', {
                'params_file': os.path.join(bringup_share, 'config', 'nav2_params_zed.yaml')})],
                condition=IfCondition(LaunchConfiguration('navigation'))),
        ]),

        TimerAction(period=20.0, actions=[rviz]),
    ])
