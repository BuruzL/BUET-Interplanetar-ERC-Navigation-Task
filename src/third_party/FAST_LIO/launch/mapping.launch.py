import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    fast_lio_path = get_package_share_directory('fast_lio')
    
    default_config_path = os.path.join(fast_lio_path, 'config')
    default_rviz_config_path = os.path.join(fast_lio_path, 'rviz', 'fastlio.rviz')
    default_slam_params = os.path.join(fast_lio_path, 'config', 'slam_params.yaml')
    default_nav2_params = os.path.join(fast_lio_path, 'config', 'fastlio_nav2_params.yaml')

    # Launch Configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    pc2_to_laserscan_config_file = LaunchConfiguration('pc2_to_laserscan_config_file')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')

    # Declare Launch Arguments
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    declare_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',
        description='Config file: mid360.yaml (real rover) or mid360_sim.yaml (Gazebo)'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )
    declare_pc2_to_laserscan_config_file_cmd = DeclareLaunchArgument(
        'pc2_to_laserscan_config_file', default_value='pc2_to_laserscan_fastlio.yaml',
        description='Pointcloud to laserscan config file'
    )
    declare_slam_params_cmd = DeclareLaunchArgument(
        'slam_params_file', default_value=default_slam_params,
        description='Full path to the ROS2 parameters file to use for slam_toolbox'
    )
    declare_nav2_params_cmd = DeclareLaunchArgument(
        'nav2_params_file', default_value=default_nav2_params,
        description='Full path to the ROS2 parameters file to use for all nav2 nodes'
    )

    # FAST-LIO Nodes
    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[PathJoinSubstitution([config_path, config_file]),
                    {'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    pc2_to_livox_node = Node(
        package='fast_lio',             
        executable='pc2_to_livox.py',   
        name='pc2_to_livox_converter',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    # Voxel-downsamples FAST-LIO's deskewed body-frame cloud to FastDEM's map
    # resolution before integration. FastDEM has no downsampling of its own and
    # /cloud_registered_body is the FULL undistorted cloud.
    cloud_downsample_node = Node(
        package='fast_lio',
        executable='cloud_downsample.py',
        name='cloud_downsample',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # TF Transform
    # camera_init_tf = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='odom_to_camera_init',
    #     arguments=['0', '0', '0', '0', '0', '0', 'odom', 'camera_init'],
    #     parameters=[{'use_sim_time': use_sim_time}]
    # )
    

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_use)
    )

    # PointCloud to LaserScan
    pc2_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[
            ('cloud_in', '/cloud_registered'),
            ('scan', '/scan')
        ],
        parameters=[PathJoinSubstitution([config_path, pc2_to_laserscan_config_file]),
                    {'use_sim_time': use_sim_time}],
        output='screen'
    )

    # SLAM Toolbox Launch
    # slam_toolbox_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])
    #     ]),
    #     launch_arguments={
    #         'slam_params_file': slam_params_file,
    #         'use_sim_time': use_sim_time
    #     }.items()
    # )

    # # Nav2 Navigation Launch
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])
        ]),
        launch_arguments={
            'params_file': nav2_params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true'
        }.items()
    )

    ld = LaunchDescription()
    
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_config_file_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    ld.add_action(declare_pc2_to_laserscan_config_file_cmd)
    ld.add_action(declare_slam_params_cmd)
    ld.add_action(declare_nav2_params_cmd)

    ld.add_action(fast_lio_node)
    #ld.add_action(camera_init_tf)
    ld.add_action(pc2_to_livox_node)
    ld.add_action(cloud_downsample_node)
    #ld.add_action(pc2_to_laserscan_node) #(no need of scan if using elevation_mapping and stvl)
    
    #ld.add_action(slam_toolbox_launch)
    

    return ld