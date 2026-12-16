"""Détecteur de panneaux ONNX.

    ros2 launch trafficbot_detection detection.launch.py                       # robot réel
    ros2 launch trafficbot_detection detection.launch.py use_sim_time:=true    # Gazebo
    ros2 launch trafficbot_detection detection.launch.py precision:=int8 publish_image:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('trafficbot_detection'),
                          'config', 'detection.yaml')

    def arg(name, value_type=str):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('release', default_value='v1_yolo11n_320'),
        DeclareLaunchArgument('precision', default_value='fp32',
                              description='fp32 | fp16 | int8'),
        DeclareLaunchArgument('publish_image', default_value='false',
                              description='Publier /traffic/detections/image avec les boîtes'),
        Node(
            package='trafficbot_detection',
            executable='detection_node',
            name='detection_node',
            output='screen',
            parameters=[config, {
                'use_sim_time': arg('use_sim_time', bool),
                'release': arg('release'),
                'precision': arg('precision'),
                'publish_image': arg('publish_image', bool),
            }],
        ),
    ])
