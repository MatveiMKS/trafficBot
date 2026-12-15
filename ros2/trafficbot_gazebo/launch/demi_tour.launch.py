#!/usr/bin/env python3
"""Test du demi-tour seul (#8) : couloir fermé, robot devant le mur du fond.

    ros2 launch trafficbot_gazebo demi_tour.launch.py
    ros2 run trafficbot_lane u_turn_check            # dans un autre terminal

Lance Gazebo avec worlds/couloir_ferme.sdf (sans panneaux, sans détecteur ni feu) et
le serveur /u_turn, qui publie directement sur /cmd_vel (pas de behavior tree ni
de mux). u_turn_check envoie le but et vérifie que le robot a tourné de 180°, qu'il
est aligné sur les murs et centré. Le robot démarre essieu à 20 cm du mur, comme
quand le suivi de couloir s'arrête au fond d'un cul-de-sac ; pour un départ
décalé ou de travers : y:=0.015 yaw:=0.1.
"""

import os

from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def serveur_demi_tour():
    try:
        lane = get_package_share_directory('trafficbot_lane')
    except PackageNotFoundError:
        return LogInfo(msg='[demi_tour] trafficbot_lane introuvable : compiler le paquet')
    return Node(
        package='trafficbot_lane', executable='u_turn_server', name='u_turn_server',
        output='screen',
        parameters=[os.path.join(lane, 'config', 'u_turn.yaml'), {'use_sim_time': True}],
    )


def generate_launch_description():
    gazebo = get_package_share_directory('trafficbot_gazebo')
    circuit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo, 'launch', 'circuit.launch.py')),
        launch_arguments={
            'world': 'couloir_ferme',
            'ground_truth': 'false',
            'traffic_light_sim': 'false',
            **{name: LaunchConfiguration(name) for name in ('gui', 'x', 'y', 'yaw')},
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Fenêtre Gazebo'),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        circuit,
        serveur_demi_tour(),
    ])
