import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('trafficbot_decision'),
                          'config', 'decision.yaml')
    return LaunchDescription([
        Node(package='trafficbot_decision', executable='decision_node',
             name='decision', parameters=[config], output='screen'),
    ])
