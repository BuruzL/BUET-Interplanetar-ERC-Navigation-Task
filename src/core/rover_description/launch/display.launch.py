import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('rover_description')
    urdf_file = os.path.join(pkg_dir, 'urdf', 'rover.urdf.xacro')
    # One description for sim and hardware; this viewer wants the sim
    # variant because it is the one with the Gazebo sensor frames.
    robot_description_content = subprocess.run(
        ['xacro', urdf_file, 'is_sim:=true'],
        capture_output=True, text=True, check=True).stdout

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description_content}]
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        )
    ])