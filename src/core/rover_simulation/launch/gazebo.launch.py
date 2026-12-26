import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    RegisterEventHandler,
    IncludeLaunchDescription,
    TimerAction,
    DeclareLaunchArgument,
    SetEnvironmentVariable
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    
    share_dir = get_package_share_directory('rover_simulation')
    desc_dir = get_package_share_directory('rover_description')
    ctrl_dir = get_package_share_directory('rover_control')
    parent_dir = os.path.dirname(share_dir)

    # Resolve model:// URIs without depending on the environment hook having
    # been sourced. The hook only takes effect in shells opened AFTER a build,
    # so a terminal left open across a rebuild would fail to find every model.
    # Note these must be the models/ and worlds/ directories themselves: a
    # model:// URI is resolved as <entry>/<uri-remainder>, so pointing at
    # share/ alone (as this did) never resolves model://erc_yard.
    set_gz_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''), ':',
            os.path.join(share_dir, 'models'), ':',
            os.path.join(share_dir, 'worlds'), ':',
            # The URDF references its meshes as package://rover_description/...,
            # and Gazebo resolves that as <entry>/rover_description/... So the
            # PARENT of rover_description's share dir has to be on the path.
            # Without it the visual meshes silently fail to load and the robot
            # is invisible in Gazebo while still being physically present.
            os.path.dirname(desc_dir), ':',
            parent_dir,
        ]
    )

    urdf_path = os.path.join(desc_dir, 'urdf', 'rover.urdf.xacro')
    robot_urdf = ParameterValue(
        Command(['xacro ', urdf_path, ' is_sim:=true sim_camera_fov:=', LaunchConfiguration('sim_camera_fov')]), value_type=str)
    
    # worlds live in the competition packages; sim_bringup passes world_file.
    # Standalone default: the ERC Mars yard.
    try:
        default_world_path = os.path.join(
            get_package_share_directory('erc_missions'), 'worlds', 'erc_yard.sdf')
    except Exception:  # noqa: BLE001
        default_world_path = ''
    bridge_config = os.path.join(share_dir, 'config', 'bridge.yaml')
    bridge_camera_config = os.path.join(share_dir, 'config', 'bridge_camera.yaml')
    bridge_lidar_config = os.path.join(share_dir, 'config', 'bridge_lidar.yaml')
    bridge_imu_config = os.path.join(share_dir, 'config', 'bridge_imu.yaml')
    pointcloud_to_laserscan_config = os.path.join(share_dir, 'config', 'pointcloud_to_laserscan.yaml')
    ekf_config_path = os.path.join(ctrl_dir, 'config', 'dual_ekf.yaml')
    
    
    spawn_delay = LaunchConfiguration('spawn_delay')
    world_file = LaunchConfiguration('world_file')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    # Tunable so the same nodes can drive the real rover: use_sim_time:=false
    # there, where /clock does not exist and everything must run on wall time.
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_spawn_delay = DeclareLaunchArgument(
        'spawn_delay',
        default_value='8.0',
        description='Seconds to wait after Gazebo starts before spawning the robot'
    )

    # Measured from the erc_yard terrain mesh in rover_simulation/models: under the robot
    # footprint at the origin the surface spans -0.060 .. -0.002 m, and the
    # lowest wheel collision sits 0.0135 m above base_footprint (0.126 m wheel
    # centre height minus the MEASURED 0.1125 m tread radius).
    #   -0.002 (terrain max) - 0.0135 (wheel offset) + 0.03 (clearance) = 0.0145
    # The rover must start RESTING. Spawning it inside the terrain makes Gazebo
    # eject it, and spawning it high makes it fall; either corrupts FAST-LIO's
    # IMU initialisation, which assumes a stationary start.
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use /clock from Gazebo. Set false on the real rover.'
    )

    # x/y/yaw are arguments because the arena worlds place the rover in a
    # marked start zone rather than at the origin. For arch_indoor.sdf the
    # start square spans x 0.25..1.75, y -0.75..0.75, so its centre is
    # (1.0, 0.0) facing +X down the arena.
    declare_spawn_x = DeclareLaunchArgument(
        'spawn_x', default_value='0.0',
        description='Spawn x. Use 1.0 for arch_indoor.sdf (start square centre).')
    declare_spawn_y = DeclareLaunchArgument(
        'spawn_y', default_value='0.0', description='Spawn y.')
    declare_spawn_yaw = DeclareLaunchArgument(
        'spawn_yaw', default_value='0.0',
        description='Spawn yaw [rad]. 0 faces +X, which is down the arena.')

    declare_spawn_z = DeclareLaunchArgument(
        'spawn_z',
        default_value='0.0145',
        description='Spawn height of base_footprint. Retune if the spawn x/y or '
                    'the world changes; the robot must start resting, not falling.'
    )

    declare_world_file = DeclareLaunchArgument(
        'world_file',
        default_value=default_world_path,
        description='Full path to the SDF world file to load in Gazebo'
    )


    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_urdf}, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    declare_gz_gui = DeclareLaunchArgument(
        'gz_gui',
        default_value='true',
        description='Run the Gazebo GUI. Set false for mission runs: the GUI '
                    'render loop was measured at 70-113%% of a CPU core and it '
                    'starves controller_server below its 20 Hz controller_'
                    'frequency, which shows up as stop-go driving. RViz already '
                    'shows the elevation map, costmaps and the planned path, so '
                    'nothing observable is lost.'
    )

    # "-r" runs on start; "-s" is server-only (no GUI).
    gz_sim_launch_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ]),
        launch_arguments={'gz_args': ['-r ', world_file]}.items(),
        condition=IfCondition(LaunchConfiguration('gz_gui'))
    )

    gz_sim_launch_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ]),
        launch_arguments={'gz_args': ['-r -s ', world_file]}.items(),
        condition=UnlessCondition(LaunchConfiguration('gz_gui'))
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-name", "my_robot", "-topic", "robot_description",
                   "-x", spawn_x, "-y", spawn_y, "-z", spawn_z,
                   "-Y", spawn_yaw],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    spawn_after_gazebo_ready = TimerAction(
        period=spawn_delay,
        actions=[spawn_robot]
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # Separate processes for the lidar and the camera: one bridge carrying
    # everything dropped ~40% of the IMU. See config/bridge.yaml.
    bridge_imu_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_imu',
        arguments=['--ros-args', '-p', f'config_file:={bridge_imu_config}'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    bridge_lidar_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_lidar',
        arguments=['--ros-args', '-p', f'config_file:={bridge_lidar_config}'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    bridge_camera_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_camera',
        arguments=['--ros-args', '-p', f'config_file:={bridge_camera_config}'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # THE base controller - the same rover_control/SwerveDriveController the
    # real rover runs (rover_control/config/controller.yaml). Replaced
    # controller.py + two JointGroup controllers.
    swerve_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["swerve_drive_controller"],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # Loaded but inactive: the web GUI switches to it for per-wheel jogging.
    manual_steer_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["manual_steer_controller", "--inactive"],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[
            ('cloud_in', '/livox/points_raw'), 
            ('scan', '/scan')       
        ],
        parameters=[pointcloud_to_laserscan_config, {'use_sim_time': use_sim_time}]
    )

    # Arbitrates every source of velocity commands into one stream. Launched
    # here, beside the base controller, because the mux belongs to the base:
    # whatever drives this rover goes through it. On the REAL rover, where
    # gazebo.launch.py is not used, launch this same node next to whatever
    # brings up the base controller, with the same config file.
    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        parameters=[os.path.join(ctrl_dir, 'config', 'twist_mux.yaml'),
                    {'use_sim_time': use_sim_time}],
        # twist_mux is the FINAL arbiter: its output is what the base drives on.
        remappings=[('/cmd_vel_out', '/swerve_drive_controller/cmd_vel')],
        output='screen'
    )

    ekf_node_odom = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        output='screen',
        # wheel odometry from swerve_drive_controller, as on the real rover
        parameters=[ekf_config_path, {'odom0': '/swerve_drive_controller/odom',
                                      'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', 'odometry/local')],
        # ekf:=false (sim_bringup's default, as on the real rover): FAST-LIO
        # broadcasts odom -> base_footprint itself and odom_relay.py republishes
        # /Odometry as /odometry/local, so there is still exactly one publisher.
        condition=IfCondition(LaunchConfiguration('ekf'))
    )

    
    # Step A: When Spawn exits -> Start Bridge and Joint State Broadcaster
    start_bridge_and_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot, 
            on_exit=[bridge_node, bridge_imu_node, bridge_lidar_node, bridge_camera_node, jsb_spawner]
        )
    )

    # Step B: When Joint State Broadcaster exits -> Start the base controller
    start_swerve_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=jsb_spawner,
            on_exit=[swerve_spawner]
        )
    )

    # Step C: When the base controller is up -> manual controller (inactive),
    # twist_mux and the EKF
    start_custom_nodes = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=swerve_spawner,
            on_exit=[manual_steer_spawner, twist_mux_node, ekf_node_odom]
        )
    )

    declare_ekf = DeclareLaunchArgument(
        'ekf', default_value='false',
        description='robot_localization EKF owns odom -> base_footprint. false: '
                    'FAST-LIO publishes it (sim_bringup ekf:=false).')

    return LaunchDescription([
        set_gz_path,
        declare_ekf,
        DeclareLaunchArgument("sim_camera_fov", default_value="1.9199"),
        declare_use_sim_time,
        declare_spawn_delay,
        declare_spawn_x,
        declare_spawn_y,
        declare_spawn_yaw,
        declare_spawn_z,
        declare_world_file,
        robot_state_publisher_node,
        declare_gz_gui,
        gz_sim_launch_gui,
        gz_sim_launch_headless,
        spawn_after_gazebo_ready,
        start_bridge_and_jsb,
        start_swerve_controller,
        start_custom_nodes,
    ])