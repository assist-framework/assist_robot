import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(Node(
        package='dummybot',
        name='defaultRobot',
        executable='dummybot',
        namespace='robot',
        output='screen',
        parameters=[
                    {'maxIt': 100},
                    {'dx': 0.001},
                   ]
    ))
    return ld
