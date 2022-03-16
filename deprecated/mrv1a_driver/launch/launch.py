import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(Node(
        package='mrv1a_driver',
        name='defaultRobot',
        executable='mrv1a_driver',
        namespace='robot',
        output='screen',
        parameters=[
                    {'jointInterpolator': 'DefaultJointInterpolator'},
                    {'maxJoint': 0.1}
                   ]
    ))
    return ld
