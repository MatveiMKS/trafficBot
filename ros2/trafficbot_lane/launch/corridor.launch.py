"""Suivi de couloir par LiDAR.

    ros2 launch trafficbot_lane corridor.launch.py                 # robot réel
    ros2 launch trafficbot_lane corridor.launch.py use_sim_time:=true   # Gazebo
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('trafficbot_lane'), 'config', 'corridor.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='trafficbot_lane',
            executable='corridor_follower',
            name='corridor_follower',
            output='screen',
            parameters=[config, {'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
        ),
    ])
