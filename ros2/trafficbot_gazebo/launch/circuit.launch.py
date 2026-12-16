#!/usr/bin/env python3
"""Lance le circuit trafficBot dans Gazebo avec le TurtleBot3 Burger Pi Cam.

    ros2 launch trafficbot_gazebo circuit.launch.py
    ros2 launch trafficbot_gazebo circuit.launch.py gui:=false      # sans fenêtre
    ros2 launch trafficbot_gazebo circuit.launch.py x:=5.0 y:=1.2 yaw:=1.57
    ros2 launch trafficbot_gazebo circuit.launch.py world:=couloir_ferme   # autre monde de worlds/

Topics ROS2 publiés : /camera/image_raw, /camera/camera_info, /scan, /odom,
/imu, /tf, /joint_states, /clock, /traffic_light/state (rouge | vert),
/traffic/detections (détecteur vérité terrain, ground_truth:=false pour le couper).
Commande : /cmd_vel. Feu fixe au rouge : traffic_light_sim:=false.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def robot_nodes(context):
    model = LaunchConfiguration('model').perform(context)
    urdf_path = os.path.join(
        get_package_share_directory('turtlebot3_descriptions'), 'urdf', model + '.urdf')
    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    # L'URDF du prof ne définit aucun frottement : Gazebo applique mu = 1 partout, y
    # compris au patin arrière fixe (caster_back_link), qui frotte alors comme une roue
    # bloquée et empêche le robot de tourner d'un côté quand il avance. Pour la
    # simulation seulement, on donne au patin un frottement faible (comme le modèle
    # TurtleBot3 de ROBOTIS). caster_friction:='' garde l'URDF tel quel.
    caster_mu = LaunchConfiguration('caster_friction').perform(context).strip()
    spawn_desc = robot_desc
    if caster_mu:
        patch = (f'  <gazebo reference="caster_back_link">\n'
                 f'    <mu1>{float(caster_mu)}</mu1>\n    <mu2>{float(caster_mu)}</mu2>\n'
                 f'  </gazebo>\n</robot>')
        spawn_desc = robot_desc[:robot_desc.rindex('</robot>')] + patch

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
    )
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', model,
            '-string', spawn_desc,
            '-x', LaunchConfiguration('x').perform(context),
            '-y', LaunchConfiguration('y').perform(context),
            '-z', '0.01',
            '-Y', LaunchConfiguration('yaw').perform(context),
        ],
    )
    return [rsp, spawn]


def generate_launch_description():
    pkg = get_package_share_directory('trafficbot_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = PathJoinSubstitution([pkg, 'worlds', [LaunchConfiguration('world'), '.sdf']])
    bridge_params = os.path.join(pkg, 'params', 'bridge.yaml')

    # Les URDF du prof référencent package://turtlebot3_descriptions/meshes/... :
    # Gazebo les cherche dans le resource path (modèles de turtlebot3_gazebo, comme
    # dans projects_empty_world.launch.py, plus le share de turtlebot3_descriptions).
    tb3_models = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')
    descr_parent = os.path.dirname(get_package_share_directory('turtlebot3_descriptions'))
    env = []
    for var in ('GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH'):
        env.append(AppendEnvironmentVariable(var, os.path.join(pkg, 'models')))  # panneaux, feu
        env.append(AppendEnvironmentVariable(var, tb3_models))
        env.append(AppendEnvironmentVariable(var, descr_parent))

    # software_rendering:=true : le serveur (capteurs : caméra, gpu_lidar) est rendu par
    # llvmpipe au lieu du GPU. Sur certaines cartes (Intel/Mesa dans la distrobox), le
    # gpu_lidar renvoie des quarts de scan entiers à -inf près des murs ; le rendu
    # logiciel les supprime (simulation ~20 % plus lente). La fenêtre garde le GPU.
    gz_server = GroupAction([
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1',
                               condition=IfCondition(LaunchConfiguration('software_rendering'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r -s -v2 ', world],
                              'on_exit_shutdown': 'true'}.items(),
        ),
    ])
    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-g -v2'}.items(),
        condition=IfCondition(LaunchConfiguration('gui')),
    )
    traffic_light = Node(
        package='trafficbot_gazebo',
        executable='traffic_light_sim.py',
        output='screen',
        parameters=[{'lights_file': os.path.join(pkg, 'params', 'traffic_lights.yaml'),
                     'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('traffic_light_sim')),
    )
    ground_truth = Node(
        package='trafficbot_gazebo',
        executable='ground_truth_detector.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('ground_truth')),
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_params, 'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='turtlebot3_burger_pi_cam',
                              description='URDF de turtlebot3_descriptions (sans .urdf)'),
        DeclareLaunchArgument('world', default_value='circuit',
                              description='Monde de worlds/ (sans .sdf) : circuit, couloir_ferme'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Ouvrir la fenêtre Gazebo'),
        DeclareLaunchArgument('traffic_light_sim', default_value='true',
                              description='Faire changer le feu simulé (sinon il reste rouge)'),
        DeclareLaunchArgument('ground_truth', default_value='true',
                              description='Publier /traffic/detections depuis Gazebo '
                                          '(false quand le vrai détecteur tourne)'),
        DeclareLaunchArgument('software_rendering', default_value='false',
                              description='Rendu logiciel des capteurs (gpu_lidar à -inf '
                                          'sur certaines cartes graphiques)'),
        DeclareLaunchArgument('caster_friction', default_value='0.01',
                              description="Frottement du patin arrière en simulation ('' : URDF du prof tel quel)"),
        DeclareLaunchArgument('x', default_value='2.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        *env,
        gz_server,
        gz_client,
        bridge,
        traffic_light,
        ground_truth,
        OpaqueFunction(function=robot_nodes),
    ])
