#!/usr/bin/env python3
"""Simulation à deux robots autonomes sur le circuit.

    ros2 launch trafficbot_decision simulation_deux_robots.launch.py
    ros2 launch trafficbot_decision simulation_deux_robots.launch.py gui:=false
    ros2 launch trafficbot_decision simulation_deux_robots.launch.py x2:=8.0 y2:=2.4 yaw2:=1.5708

Chaque robot a son namespace (/robot1, /robot2) et sa propre chaîne complète, comme
simulation.launch.py : Gazebo (robot.launch.py), détecteur vérité terrain, behavior
tree, mux /cmd_vel, suivi de couloir et serveur de demi-tour. Le feu
(/traffic_light/state) et l'horloge sont partagés.

coordination:=lidar (défaut) : chaque robot évite l'autre avec son seul LiDAR, comme sur
les vrais robots (robots_lidar.py). coordination:=gazebo : le nœud `flotte` coordonne les
deux robots avec les poses exactes de Gazebo (flotte.py). Dans les deux cas :
  - distance de sécurité : un robot s'arrête derrière l'autre (DISTANCE_SECURITE) ;
  - intersections : un robot à la fois (CEDER_PASSAGE) ;
  - face à face dans un couloir : robot2 fait demi-tour, robot1 attend.

Positions de départ par défaut, choisies pour que les deux robots se disputent J2 :
  robot1 en (6.0, 4.8) vers l'ouest, sur la route du haut : il arrive au feu de J2 ;
  robot2 en (4.0, 3.2) vers le nord, sur la route du milieu : il arrive à J2 par le
  sud (pas de feu) et tourne à gauche (vers l'ouest) à cause de interdit_droite.
Le premier engagé passe, l'autre cède ; ensuite ils roulent l'un derrière l'autre
vers l'ouest et le second garde ses distances. Pour un simple suivi en file :
x1:=3.0 y1:=0.0 yaw1:=0.0 x2:=2.0 y2:=0.0 yaw2:=0.0.
Suivre : ros2 topic echo /robot1/decision/state (et /flotte/reservations avec gazebo).
"""

import os

import yaml
from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace

ROBOTS = ('robot1', 'robot2')
DEPARTS = {'robot1': ('6.0', '4.8', '3.1416'), 'robot2': ('4.0', '3.2', '1.5708')}
ECART_FACE_A_FACE = 10.0     # s, plus long qu'un demi-tour
SIM_TIME = {'use_sim_time': True}


def params_du_noeud(fichier, noeud):
    """Paramètres d'un nœud lus dans son YAML.

    Le YAML est indexé par le nom du nœud sans namespace (« decision: »), qui ne
    correspond pas à /robot1/decision : on passe donc les valeurs directement.
    """
    with open(fichier) as f:
        return yaml.safe_load(f)[noeud]['ros__parameters']


def chaine_robot(context, ns):
    pkg = get_package_share_directory('trafficbot_decision')
    gazebo = get_package_share_directory('trafficbot_gazebo')
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    i = ns[-1]

    # robot.launch.py met lui-même ses nœuds dans le namespace : hors du groupe
    # PushRosNamespace (sinon /robot1/robot1/...), mais dans un groupe à part pour que
    # ses arguments (x, y, namespace...) ne débordent pas sur l'autre robot.
    gazebo_robot = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo, 'launch', 'robot.launch.py')),
        launch_arguments={
            'namespace': ns, 'ground_truth': lc('ground_truth'),
            'x': lc('x' + i), 'y': lc('y' + i), 'yaw': lc('yaw' + i),
        }.items(),
    )])
    actions = [
        Node(package='trafficbot_decision', executable='decision_node', name='decision',
             output='screen',
             parameters=[params_du_noeud(os.path.join(pkg, 'config', 'decision.yaml'),
                                         'decision'), SIM_TIME]),
        Node(package='trafficbot_decision', executable='cmd_vel_mux', name='cmd_vel_mux',
             output='screen',
             parameters=[params_du_noeud(os.path.join(pkg, 'config', 'cmd_vel_mux.yaml'),
                                         'cmd_vel_mux'), SIM_TIME]),
    ]
    if lc('coordination') == 'lidar':
        # délai différent pour chaque robot : le dernier fait demi-tour, les autres attendent
        rang = len(ROBOTS) - 1 - ROBOTS.index(ns)
        params = params_du_noeud(os.path.join(pkg, 'config', 'robots_lidar.yaml'),
                                 'robots_lidar')
        params['delai_face_a_face'] += ECART_FACE_A_FACE * rang
        actions.append(Node(package='trafficbot_decision', executable='robots_lidar',
                            name='robots_lidar', output='screen',
                            parameters=[params, SIM_TIME]))
    try:
        lane = get_package_share_directory('trafficbot_lane')
    except PackageNotFoundError:
        lane = None
        actions.append(LogInfo(msg=f'[{ns}] trafficbot_lane introuvable : pas de suivi de '
                                   'couloir ni de serveur /u_turn'))
    if lane:
        # Noms relatifs : cmd_vel -> /robotN/cmd_vel/corridor (le mux publie /robotN/cmd_vel)
        actions.append(Node(
            package='trafficbot_lane', executable='corridor_follower',
            name='corridor_follower', output='screen', parameters=[SIM_TIME],
            remappings=[('cmd_vel', 'cmd_vel/corridor')]))
        actions.append(Node(
            package='trafficbot_lane', executable='u_turn_server',
            name='u_turn_server', output='screen',
            parameters=[params_du_noeud(os.path.join(lane, 'config', 'u_turn.yaml'),
                                        'u_turn_server'), SIM_TIME],
            remappings=[('cmd_vel', 'cmd_vel/u_turn')]))
    return [gazebo_robot, GroupAction([PushRosNamespace(ns), *actions])]


def robots(context):
    return [a for ns in ROBOTS for a in chaine_robot(context, ns)]


def generate_launch_description():
    pkg = get_package_share_directory('trafficbot_decision')
    gazebo = get_package_share_directory('trafficbot_gazebo')

    circuit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo, 'launch', 'circuit.launch.py')),
        launch_arguments={'robot': 'false', 'gui': LaunchConfiguration('gui'),
                          'traffic_light_sim': LaunchConfiguration('traffic_light_sim')}.items(),
    )
    flotte = Node(
        package='trafficbot_decision', executable='flotte_node', name='flotte',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'flotte.yaml'),
                    {'robots': list(ROBOTS)}, SIM_TIME],
        condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('coordination'), "' == 'gazebo'"])),
    )

    args = [
        DeclareLaunchArgument('gui', default_value='true', description='Fenêtre Gazebo'),
        DeclareLaunchArgument('coordination', default_value='lidar',
                              choices=['lidar', 'gazebo'],
                              description='lidar : chaque robot avec son LiDAR ; '
                                          'gazebo : nœud flotte, poses exactes'),
        DeclareLaunchArgument('ground_truth', default_value='true',
                              description='Détecteur vérité terrain de chaque robot'),
        DeclareLaunchArgument('traffic_light_sim', default_value='true',
                              description='Feu simulé qui change de couleur'),
    ]
    for ns, (x, y, yaw) in DEPARTS.items():
        i = ns[-1]
        args += [DeclareLaunchArgument('x' + i, default_value=x),
                 DeclareLaunchArgument('y' + i, default_value=y),
                 DeclareLaunchArgument('yaw' + i, default_value=yaw)]

    return LaunchDescription([
        *args,
        circuit,
        flotte,
        OpaqueFunction(function=robots),
    ])
