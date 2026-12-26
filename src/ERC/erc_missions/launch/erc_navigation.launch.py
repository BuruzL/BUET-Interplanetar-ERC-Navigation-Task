"""ERC end-to-end autonomous mission. ROS 2 Jazzy + Gazebo Harmonic."""
from pathlib import Path
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,TimerAction,ExecuteProcess,RegisterEventHandler,EmitEvent,GroupAction,SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    erc=Path(get_package_share_directory('erc_missions')); cfg=erc/'config'
    bringup=Path(get_package_share_directory('rover_bringup'))
    lc=LaunchConfiguration
    common={'use_sim_time':True}
    sim=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup/'launch/sim_bringup.launch.py')),
        launch_arguments=dict(world='erc_yard',nav='gseg',loop_closure='false',external_map_odom='true',
          ekf='false',navigation='false',aruco='false',map_saver='false',web_gui='false',foxglove='false',rviz='false',
          gz_gui=lc('gz_gui'),sim_camera_fov=lc('camera_fov'),spawn_x=lc('spawn_x'),spawn_y=lc('spawn_y'),spawn_z=lc('spawn_z'),spawn_yaw=lc('spawn_yaw')).items())
    mask=Node(package='nav2_map_server',executable='map_server',name='erc_mask_server',output='screen',
        parameters=[common,dict(yaml_filename=lc('mask_file'),topic_name='/erc/keepout_mask',frame_id='map')])
    info=Node(package='nav2_map_server',executable='costmap_filter_info_server',name='erc_filter_info_server',output='screen',
        parameters=[common,dict(type=0,filter_info_topic='/erc/keepout_filter_info',mask_topic='/erc/keepout_mask',base=0.0,multiplier=1.0)])
    life=Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='erc_keepout_lifecycle',output='screen',
        parameters=[common,dict(autostart=True,node_names=['erc_mask_server','erc_filter_info_server'])])
    localizer=Node(package='erc_missions',executable='aruco_localizer.py',output='screen',
        parameters=[common,dict(landmarks_file=str(cfg/'aruco_landmarks.json'),boundary_file=lc('boundary_file'),
          correction_enabled=ParameterValue(lc('marker_correction'),value_type=bool))])
    nav=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup/'launch/ground_navigation.launch.py')),
        launch_arguments=dict(use_sim_time='true',params_file=lc('nav_params')).items())
    mission=Node(package='erc_missions',executable='mission.py',output='screen',
        condition=IfCondition(lc('mission_enabled')),
        parameters=[common,dict(waypoints_file=lc('waypoints_file'),boundary_file=lc('boundary_file'))])
    recorder=ExecuteProcess(cmd=['ros2','bag','record','--storage','sqlite3','--use-sim-time','-o',lc('bag'),
       '/plan','/odometry/filtered','/ground_truth/odom','/erc/mission_events','/erc/start_pose'],
       output='screen',condition=IfCondition(lc('record')))
    return LaunchDescription([
        DeclareLaunchArgument('camera_fov',default_value='1.0472',description='ERC camera horizontal FOV radians; 60 deg improves small tag resolution'),
        DeclareLaunchArgument('gz_gui',default_value='false'),DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('spawn_x',default_value=''),DeclareLaunchArgument('spawn_y',default_value=''),
        DeclareLaunchArgument('spawn_z',default_value=''),DeclareLaunchArgument('spawn_yaw',default_value=''),
        DeclareLaunchArgument('marker_correction',default_value='true'),
        DeclareLaunchArgument('mission_enabled',default_value='true',description='false for stationary localization preflight'),
        DeclareLaunchArgument('record',default_value='true'),
        DeclareLaunchArgument('bag',default_value='erc_run_'+datetime.now().strftime('%Y%m%d_%H%M%S')),
        DeclareLaunchArgument('waypoints_file',default_value=str(cfg/'waypoints.yaml')),
        DeclareLaunchArgument('boundary_file',default_value=str(cfg/'erc_yard_boundary.json')),
        DeclareLaunchArgument('mask_file',default_value=str(cfg/'erc_keepout.yaml')),
        DeclareLaunchArgument('nav_params',default_value=str(cfg/'nav2_erc.yaml')),
        # Keep robot bringup autonomous and leave map -> odom solely to ERC.
        SetLaunchConfiguration('erc_rviz_enabled', lc('rviz')),
        recorder,GroupAction([sim],scoped=False),mask,info,life,
        TimerAction(period=32.,actions=[
            Node(package='rover_simulation',executable='optical_frame_restamp.py',output='screen',parameters=[common]),
            localizer]),
        TimerAction(period=46.,actions=[GroupAction([nav],scoped=False)]),
        TimerAction(period=50.,actions=[mission,
            Node(package='rviz2',executable='rviz2',arguments=['-d',str(cfg/'erc_navigation.rviz')],
                 parameters=[common],condition=IfCondition(lc('erc_rviz_enabled')),output='screen')]),
        RegisterEventHandler(OnProcessExit(target_action=mission,on_exit=[EmitEvent(event=Shutdown(reason='ERC mission ended; finalize rosbag'))]))
    ])
