#!/usr/bin/env python3
"""Génère un dataset annoté automatiquement depuis Gazebo (ticket #23).

    ros2 launch trafficbot_gazebo dataset.launch.py n_images:=2000
    ros2 launch trafficbot_gazebo dataset.launch.py n_images:=100 out_dir:=/tmp/essai seed:=1

Lance le circuit sans fenêtre (feu simulé actif, détecteur vérité terrain coupé),
puis scripts/dataset_collector.py ; tout s'arrête quand les images sont écrites.
Paramètres détaillés : en-tête de dataset_collector.py et README du paquet.
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('trafficbot_gazebo')
    default_out = os.path.expanduser('~/trafficbot_dataset/' + time.strftime('%Y%m%d_%H%M%S'))

    circuit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'circuit.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'ground_truth': 'false',
                          'traffic_light_sim': 'true'}.items(),
    )
    collector = Node(
        package='trafficbot_gazebo',
        executable='dataset_collector.py',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'views_file': os.path.join(pkg, 'params', 'dataset_views.yaml'),
            'out_dir': LaunchConfiguration('out_dir'),
            'n_images': LaunchConfiguration('n_images'),
            'seed': LaunchConfiguration('seed'),
        }],
    )
    stop_all = RegisterEventHandler(OnProcessExit(
        target_action=collector, on_exit=[EmitEvent(event=Shutdown(reason='dataset écrit'))]))

    return LaunchDescription([
        DeclareLaunchArgument('n_images', default_value='500'),
        DeclareLaunchArgument('out_dir', default_value=default_out),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('gui', default_value='false'),
        circuit,
        collector,
        stop_all,
    ])
