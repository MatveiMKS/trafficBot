#!/usr/bin/env python3
"""RViz2 avec la vue du robot : caméra, LiDAR, modèle du robot, vue qui le suit.

    ros2 launch trafficbot_gazebo rviz.launch.py                 # simulation (temps simulé)
    ros2 launch trafficbot_gazebo rviz.launch.py use_sim_time:=false   # robot réel

À lancer en plus de la simulation (circuit.launch.py ou simulation.launch.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('trafficbot_gazebo'), 'rviz',
                          'trafficbot.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', config],
            parameters=[{'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
            output='screen',
        ),
    ])
