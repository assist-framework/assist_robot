import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(Node(
        package='robot_gui',
        name='robot_gui',
        executable='robot_gui',
        namespace='robot',
        output='screen',
        parameters=[
            {'joint_command': 'joint_interpolator'},
            {'robot': 'defaultRobot'}
            ]
    ))
    return ld
