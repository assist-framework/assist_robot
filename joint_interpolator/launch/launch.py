import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(Node(
        package='joint_interpolator',
        name='joint_interpolator',
        executable='joint_interpolator',
        namespace='robot',
        output='screen',
        parameters=[
                    {'robot': 'defaultRobot'},
                    {'interpolation': 0.01}
                   ]
    ))
    return ld
