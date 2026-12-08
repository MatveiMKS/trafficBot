#!/usr/bin/env python3
"""Simulation complète : Gazebo, behavior tree, suivi de couloir et mux /cmd_vel.

    ros2 launch trafficbot_decision simulation.launch.py
    ros2 launch trafficbot_decision simulation.launch.py gui:=false x:=2.5 y:=0.6 yaw:=1.57
    ros2 launch trafficbot_decision simulation.launch.py suivi_couloir:=false

Le suivi de couloir (`trafficbot_lane`, #5) publie sur /cmd_vel/corridor (remappé) ;
le mux est seul à publier sur /cmd_vel. Tant que `trafficbot_lane` n'est pas
compilé, il est sauté et le robot reste arrêté en SUIVRE (zero_timeout_source).
"""

import os

from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_TIME = {'use_sim_time': True}


def suivi_couloir(context):
    if LaunchConfiguration('suivi_couloir').perform(context).lower() != 'true':
        return []
    try:
        get_package_share_directory('trafficbot_lane')
    except PackageNotFoundError:
        return [LogInfo(msg='[simulation] trafficbot_lane (#5) introuvable : '
                            'suivi de couloir non lancé, le robot ne roulera pas')]
    return [Node(
        package='trafficbot_lane', executable='corridor_follower',
        name='corridor_follower', output='screen',
        parameters=[SIM_TIME],
        remappings=[('/cmd_vel', '/cmd_vel/corridor'), ('cmd_vel', '/cmd_vel/corridor')],
    )]


def generate_launch_description():
    pkg = get_package_share_directory('trafficbot_decision')
    gazebo = get_package_share_directory('trafficbot_gazebo')

    circuit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo, 'launch', 'circuit.launch.py')),
        launch_arguments={
            name: LaunchConfiguration(name)
            for name in ('gui', 'ground_truth', 'traffic_light_sim', 'x', 'y', 'yaw')
        }.items(),
    )
    decision = Node(
        package='trafficbot_decision', executable='decision_node', name='decision',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'decision.yaml'), SIM_TIME],
    )
    mux = Node(
        package='trafficbot_decision', executable='cmd_vel_mux', name='cmd_vel_mux',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'cmd_vel_mux.yaml'), SIM_TIME],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Fenêtre Gazebo'),
        DeclareLaunchArgument('ground_truth', default_value='true',
                              description='Détecteur vérité terrain sur /traffic/detections'),
        DeclareLaunchArgument('traffic_light_sim', default_value='true',
                              description='Feu simulé qui change de couleur'),
        DeclareLaunchArgument('suivi_couloir', default_value='true',
                              description='Lancer corridor_follower (#5) s\'il est compilé'),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        circuit,
        decision,
        mux,
        OpaqueFunction(function=suivi_couloir),
    ])
