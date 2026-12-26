"""Drivetrain only: ros2_control on the Steadywin swerve modules, plus twist_mux.

    ros2 launch rover_bringup drivetrain.launch.py                        # real CAN
    ros2 launch rover_bringup drivetrain.launch.py use_mock_hardware:=true

What it starts:
    CAN link up (bring_up_can), robot_state_publisher (+ /robot_description),
    controller_manager with steadywin_hardware, and the controllers:
        joint_state_broadcaster     active
        swerve_drive_controller     active    cmd_vel -> wheels (Nav2, GUI, scripts)
        manual_steer_controller     inactive  joint path: steering positions
        wheel_velocity_controller   inactive  joint path: drive velocities
    twist_mux (/cmd_vel, /cmd_vel_nav, _key, _joy, _web -> swerve_drive_controller)
    suspension_state_publisher (the two passive rocker joints, for TF)

wheel_control_gui starts this itself from its ros2_control backend, and
real_bringup.launch.py includes it as the drivetrain stage.

Only ONE program may drive can0. On real hardware this refuses to open the
bus while wheel-control.service (the standalone GUI) is running.
"""
import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = get_package_share_directory('rover_bringup')
    control_share = get_package_share_directory('rover_control')
    controllers = os.path.join(bringup_share, 'config', 'swerve_controllers.yaml')
    twist_mux_cfg = os.path.join(control_share, 'config', 'twist_mux.yaml')

    can_interface = LaunchConfiguration('can_interface')
    # Wall time on the robot. Nothing publishes /clock.
    use_sim_time = {'use_sim_time': False}

    # ParameterValue(..., value_type=str) is required or launch tries to parse
    # the XML as YAML.
    robot_description = ParameterValue(
        Command([
            'xacro ', PathJoinSubstitution(
                [FindPackageShare('rover_description'), 'urdf', 'rover.urdf.xacro']),
            ' can_interface:=', can_interface,
            ' zero_on_activate:=', LaunchConfiguration('zero_on_activate'),
            ' use_mock_hardware:=', LaunchConfiguration('use_mock_hardware'),
        ]), value_type=str)

    # ---- CAN link ------------------------------------------------------------
    # 'ip link set up' on an already-up interface is harmless, so this is safe
    # to run every launch; the guard keeps a missing interface from aborting.
    can_up = ExecuteProcess(
        cmd=['bash', '-c', [
            'ip link show ', can_interface, ' >/dev/null 2>&1 && { '
            'ip link set ', can_interface, ' down 2>/dev/null; '
            'ip link set ', can_interface, ' type can bitrate ',
            LaunchConfiguration('bitrate'), ' 2>/dev/null; '
            'ip link set ', can_interface, ' up 2>/dev/null && '
            'echo "[can] ', can_interface, ' up"; } || '
            'echo "[can] ', can_interface, ' NOT AVAILABLE - check wiring/permissions"']],
        # Nothing to bring up when the hardware is mocked.
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('bring_up_can'), "' == 'true' and '",
            LaunchConfiguration('use_mock_hardware'), "' != 'true'"])),
        output='screen')

    # ---- controller_manager ----------------------------------------------------
    control_node = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[controllers, use_sim_time],
        output='screen', emulate_tty=True)

    # wheel-control.service (the standalone swerve server + GUI in
    # ~/Documents/steadywin-swerve-drive-control-system) also drives can0.
    # Two masters on one bus fight over every motor. On real hardware the
    # launch therefore STOPS that service first (stop_wheel_control:=true, the
    # default) and waits until it has let go of can0 - its shutdown disables
    # every motor. Passwordless via /etc/sudoers.d/wheel-control (exactly
    # 'systemctl stop|start wheel-control.service'). If it cannot be stopped,
    # or stop_wheel_control:=false, the launch refuses to open the bus.
    SERVICE = 'wheel-control.service'

    def service_active():
        return subprocess.run(['systemctl', 'is-active', '--quiet', SERVICE]).returncode == 0

    def standalone_gui_pids():
        """A wheel_control_gui started BY HAND (python3 main.py in a terminal,
        e.g. the ~/Documents copy) owns can0 just like the service - but is not
        the service, so the service check never saw it (2026-10-01: it ran
        ENABLED next to ros2_control - two CAN masters). Not the ROS GUI
        (--backend ros2_control) and not the service's own process."""
        svc_pid = subprocess.run(['systemctl', 'show', '-p', 'MainPID', '--value', SERVICE],
                                 capture_output=True, text=True).stdout.strip()
        pids = []
        for d in os.listdir('/proc'):
            if not d.isdigit() or d == svc_pid or int(d) == os.getpid():
                continue
            try:
                argv = open(f'/proc/{d}/cmdline', 'rb').read().split(b'\0')
                cwd = os.readlink(f'/proc/{d}/cwd')
            except OSError:
                continue
            args = [a.decode(errors='replace') for a in argv if a]
            if (len(args) >= 2 and 'python' in os.path.basename(args[0])
                    and os.path.basename(args[1]) == 'main.py'
                    and 'ros2_control' not in args
                    and (cwd.endswith('wheel_control_gui') or 'wheel_control_gui' in args[1])):
                pids.append((int(d), cwd))
        return pids

    def stop_standalone_guis():
        for pid, cwd in standalone_gui_pids():
            print(f'\033[33m  ⚠ wheel_control_gui started by hand (pid {pid}, {cwd}) owns can0 - '
                  'stopping it (its shutdown releases every motor)...\033[0m', flush=True)
            for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0)):
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    break
                t = time.time()
                while time.time() - t < wait and os.path.exists(f'/proc/{pid}'):
                    time.sleep(0.2)
                if not os.path.exists(f'/proc/{pid}'):
                    break
            print(('\033[32m  ✔ stopped' if not os.path.exists(f'/proc/{pid}') else
                   '\033[31m  ✘ could NOT stop') + f' the hand-started GUI (pid {pid})\033[0m',
                  flush=True)

    def drivetrain_or_refuse(context, actions):
        mock = LaunchConfiguration('use_mock_hardware').perform(context) == 'true'
        if not mock and LaunchConfiguration('stop_wheel_control').perform(context) == 'true':
            stop_standalone_guis()
        if mock or not service_active():
            return actions
        if LaunchConfiguration('stop_wheel_control').perform(context) == 'true':
            print(f'\033[33m  ⚠ {SERVICE} owns can0 - stopping it so ros2_control can take '
                  'the bus (its shutdown releases every motor)...\033[0m', flush=True)
            r = subprocess.run(['sudo', '-n', 'systemctl', 'stop', SERVICE],
                               capture_output=True, text=True, timeout=30)
            for _ in range(40):                       # up to 20 s (TimeoutStopSec 15)
                if not service_active():
                    break
                time.sleep(0.5)
            if not service_active():
                print(f'\033[32m  ✔ {SERVICE} stopped - can0 is free; ros2_control and the '
                      'ROS web GUI take over (sudo systemctl start '
                      f'{SERVICE} to go back)\033[0m', flush=True)
                return actions
            why = (r.stderr or r.stdout).strip() or 'still active after 20 s'
            return [LogInfo(msg=(
                f'\n\033[31m  ✘ could not stop {SERVICE}: {why}\n'
                '    passwordless stop needs /etc/sudoers.d/wheel-control; or stop it by hand:\n'
                f'    sudo systemctl stop {SERVICE}\033[0m\n')),
                    Shutdown(reason=f'{SERVICE} still owns the CAN bus')]
        return [LogInfo(msg=(
            f'\n\033[31m  ✘ REFUSING to open the CAN bus: {SERVICE} is running and already '
            f'drives it (stop_wheel_control:=false).\n    sudo systemctl stop {SERVICE}   '
            '(or use_mock_hardware:=true)\033[0m\n')),
                Shutdown(reason=f'{SERVICE} owns the CAN bus')]

    # robot_state_publisher owns the TF tree from the URDF and also publishes
    # /robot_description, which is where controller_manager reads it from.
    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}, use_sim_time],
        output='screen')

    def spawner(name, *extra):
        return Node(
            package='controller_manager', executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager', *extra],
            output='screen')

    jsb = spawner('joint_state_broadcaster')
    swerve = spawner('swerve_drive_controller')
    # Loaded but inactive: they claim the same interfaces as the swerve
    # controller, so the resource manager would refuse both at once.
    # wheel_control_gui switches to them for its joint path.
    manual = spawner('manual_steer_controller', '--inactive')
    wheel_vel = spawner('wheel_velocity_controller', '--inactive')

    # The rocker suspension is PASSIVE and unsensed on the real rover, but its
    # two revolute joints sit between base_link and every wheel module. Without
    # a position for them robot_state_publisher cannot complete the chain and
    # all eight wheel links disappear from TF. Publish them at zero.
    # NOT joint_state_publisher: with no source it publishes EVERY movable
    # joint in the URDF, fighting joint_state_broadcaster for the same topic.
    suspension_states = Node(
        package='rover_bringup', executable='suspension_state_publisher.py',
        name='suspension_state_publisher',
        parameters=[{'rate': 20.0}, use_sim_time],
        output='screen')

    # twist_mux is the FINAL arbiter and the only publisher of drivetrain
    # commands, so a human input always wins outright over autonomy.
    twist_mux = Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        parameters=[twist_mux_cfg, use_sim_time],
        remappings=[('/cmd_vel_out', '/swerve_drive_controller/cmd_vel')],
        output='screen')

    return LaunchDescription([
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
            'stop_wheel_control', default_value='true',
            description='Real hardware: stop wheel-control.service (the standalone GUI, '
                        'which owns can0) before opening the bus. false = refuse instead.'),
        DeclareLaunchArgument(
            'zero_on_activate', default_value='false',
            description='false: trust the zero stored in the drivers (Set Home / '
                        '0xB1), like the standalone GUI. true: take the steering '
                        'position at activation as zero, in software only.'),

        robot_state_pub,
        OpaqueFunction(function=lambda ctx: drivetrain_or_refuse(
            ctx, [can_up, control_node])),

        # Chain the spawners so /joint_states exists before anything reads it.
        jsb,
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[swerve])),
        RegisterEventHandler(OnProcessExit(target_action=swerve, on_exit=[manual])),
        RegisterEventHandler(OnProcessExit(target_action=manual, on_exit=[wheel_vel])),

        twist_mux,
        suspension_states,
    ])
