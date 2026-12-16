#!/usr/bin/env python3
"""Simulation complète : Gazebo, behavior tree, suivi de couloir, demi-tour et mux /cmd_vel.

    ros2 launch trafficbot_decision simulation.launch.py
    ros2 launch trafficbot_decision simulation.launch.py detector:=onnx precision:=int8
    ros2 launch trafficbot_decision simulation.launch.py gui:=false x:=5.0 y:=1.2 yaw:=1.57
    ros2 launch trafficbot_decision simulation.launch.py suivi_couloir:=false
    ros2 launch trafficbot_decision simulation.launch.py demi_tour:=false

Le suivi de couloir (`trafficbot_lane`, #5) publie sur /cmd_vel/corridor et le
serveur de demi-tour (`/u_turn`, #8) sur /cmd_vel/u_turn (remappés) ; le mux est
seul à publier sur /cmd_vel. Tant que `trafficbot_lane` n'est pas compilé, les deux
sont sautés : le robot reste arrêté en SUIVRE (zero_timeout_source) et le mux simule
le demi-tour (demi_tour_simule).

detector:=ground_truth (défaut) : /traffic/detections vient de Gazebo
(ground_truth_detector). detector:=onnx : le détecteur vérité terrain est coupé et
detection_node (trafficbot_detection) analyse l'image avec le modèle ONNX.
Avec detector:=onnx, la décision ne lit plus /traffic_light/state (source_feu:
vision) : panneaux et feu viennent uniquement de la caméra. traffic_light_sim
continue de faire changer le feu dans Gazebo.
"""

import os

from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

SIM_TIME = {'use_sim_time': True}
DETECTORS = ('ground_truth', 'onnx')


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


def demi_tour(context):
    if LaunchConfiguration('demi_tour').perform(context).lower() != 'true':
        return []
    try:
        lane = get_package_share_directory('trafficbot_lane')
    except PackageNotFoundError:
        return [LogInfo(msg='[simulation] trafficbot_lane (#8) introuvable : '
                            'serveur /u_turn non lancé, demi-tour simulé par le mux')]
    return [Node(
        package='trafficbot_lane', executable='u_turn_server',
        name='u_turn_server', output='screen',
        parameters=[os.path.join(lane, 'config', 'u_turn.yaml'), SIM_TIME],
        remappings=[('/cmd_vel', '/cmd_vel/u_turn'), ('cmd_vel', '/cmd_vel/u_turn')],
    )]


def detecteur_onnx(context):
    detector = LaunchConfiguration('detector').perform(context)
    if detector not in DETECTORS:
        raise RuntimeError(f"detector:={detector} : valeurs possibles {', '.join(DETECTORS)}")
    if detector != 'onnx':
        return []
    try:
        pkg = get_package_share_directory('trafficbot_detection')
    except PackageNotFoundError:
        raise RuntimeError('detector:=onnx mais trafficbot_detection n\'est pas compilé')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'detection.launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'precision': LaunchConfiguration('precision'),
                          'publish_image': LaunchConfiguration('publish_image')}.items(),
    )]


def generate_launch_description():
    pkg = get_package_share_directory('trafficbot_decision')
    gazebo = get_package_share_directory('trafficbot_gazebo')

    circuit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo, 'launch', 'circuit.launch.py')),
        launch_arguments={
            **{name: LaunchConfiguration(name)
               for name in ('gui', 'traffic_light_sim', 'x', 'y', 'yaw')},
            # le détecteur ONNX remplace le détecteur vérité terrain
            'ground_truth': PythonExpression([
                "'false' if '", LaunchConfiguration('detector'), "' == 'onnx' else '",
                LaunchConfiguration('ground_truth'), "'"]),
        }.items(),
    )
    decision = Node(
        package='trafficbot_decision', executable='decision_node', name='decision',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'decision.yaml'), SIM_TIME, {
            # detector:=onnx : la décision ne connaît le feu que par la caméra
            # (/traffic_light/state ignoré), comme les panneaux
            'source_feu': PythonExpression([
                "'vision' if '", LaunchConfiguration('detector'), "' == 'onnx' else 'topic'"]),
        }],
    )
    mux = Node(
        package='trafficbot_decision', executable='cmd_vel_mux', name='cmd_vel_mux',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'cmd_vel_mux.yaml'), SIM_TIME],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Fenêtre Gazebo'),
        DeclareLaunchArgument('detector', default_value='ground_truth',
                              description='ground_truth (Gazebo) ou onnx (trafficbot_detection)'),
        DeclareLaunchArgument('precision', default_value='fp32',
                              description='Modèle ONNX avec detector:=onnx : fp32 | fp16 | int8'),
        DeclareLaunchArgument('publish_image', default_value='false',
                              description='detector:=onnx : publier /traffic/detections/image'),
        DeclareLaunchArgument('ground_truth', default_value='true',
                              description='Détecteur vérité terrain sur /traffic/detections '
                                          '(ignoré avec detector:=onnx)'),
        DeclareLaunchArgument('traffic_light_sim', default_value='true',
                              description='Feu simulé qui change de couleur'),
        DeclareLaunchArgument('suivi_couloir', default_value='true',
                              description='Lancer corridor_follower (#5) s\'il est compilé'),
        DeclareLaunchArgument('demi_tour', default_value='true',
                              description='Lancer le serveur /u_turn (#8) s\'il est compilé'),
        DeclareLaunchArgument('x', default_value='2.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        # en premier : une valeur de detector invalide arrête tout avant le lancement
        OpaqueFunction(function=detecteur_onnx),
        circuit,
        decision,
        mux,
        OpaqueFunction(function=suivi_couloir),
        OpaqueFunction(function=demi_tour),
    ])
