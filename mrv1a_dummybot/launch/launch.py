import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(Node(
        package='ros2_robot_mrv1a_dummybot',
        name='mrv1a_driver',
        executable='ros2_robot_mrv1a_dummybot',
        namespace='robot',
        output='screen',
        parameters=[
                    {'jointInterpolator': 'DefaultJointInterpolator'},
                    {'maxJoint': 0.1}
                   ]
    ))
    return ld
