#!/usr/bin/env python3
"""Fait apparaître un TurtleBot3 Burger Pi Cam dans un monde Gazebo déjà lancé.

Inclus par circuit.launch.py (un robot, sans namespace) et par
trafficbot_decision/simulation_deux_robots.launch.py (un namespace par robot).

    ros2 launch trafficbot_gazebo robot.launch.py namespace:=robot2 x:=4.0 y:=1.2 yaw:=1.57

Avec namespace:=robotN, tout ce qui concerne le robot est sous /robotN :
  - entité Gazebo « robotN », topics Gazebo du robot préfixés (/robotN/cmd_vel,
    /robotN/scan, /robotN/rgb_camera/image...) pour que deux robots ne se mélangent pas ;
  - topics ROS /robotN/cmd_vel, /robotN/scan, /robotN/odom, /robotN/camera/image_raw,
    /robotN/tf... (pont ros_gz et robot_state_publisher dans le namespace) ;
  - détecteur vérité terrain sur /robotN/traffic/detections.
Les frames TF gardent leur nom (odom, base_footprint...) : chaque robot a son
propre arbre TF sur /robotN/tf, comme dans Nav2 en multi-robot.
Sans namespace, rien ne change par rapport au lancement à un robot.
"""

import os
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Entrées de bridge.yaml qui concernent le monde, pas un robot (circuit.launch.py)
TOPICS_MONDE = ('clock', 'gazebo/pose_info')


def urdf_pour_gazebo(robot_desc, caster_mu, namespace):
    """URDF envoyé à Gazebo : frottement du patin arrière et topics du robot préfixés."""
    desc = robot_desc
    # L'URDF du prof ne définit aucun frottement : Gazebo applique mu = 1 partout, y
    # compris au patin arrière fixe (caster_back_link), qui frotte alors comme une roue
    # bloquée et empêche le robot de tourner d'un côté quand il avance. Pour la
    # simulation seulement, on donne au patin un frottement faible (comme le modèle
    # TurtleBot3 de ROBOTIS). caster_friction:='' garde l'URDF tel quel.
    if caster_mu:
        patch = (f'  <gazebo reference="caster_back_link">\n'
                 f'    <mu1>{float(caster_mu)}</mu1>\n    <mu2>{float(caster_mu)}</mu2>\n'
                 f'  </gazebo>\n</robot>')
        desc = desc[:desc.rindex('</robot>')] + patch
    if namespace:
        # <topic>scan</topic> -> <topic>/robot2/scan</topic>, idem odom_topic, tf_topic
        # (/tf -> /robot2/tf). camera_info suit le topic de l'image.
        desc = re.sub(
            r'<(topic|odom_topic|tf_topic)>\s*/?([^<\s]+)\s*</\1>',
            lambda m: f'<{m.group(1)}>/{namespace}/{m.group(2)}</{m.group(1)}>', desc)
    return desc


def bridge_robot(pkg, namespace):
    """Fichier de config du pont pour ce robot (topics Gazebo préfixés si namespace)."""
    with open(os.path.join(pkg, 'params', 'bridge.yaml')) as f:
        entries = yaml.safe_load(f)
    out = []
    for e in entries:
        if e['ros_topic_name'] in TOPICS_MONDE:
            continue
        e = dict(e)
        if namespace:
            e['gz_topic_name'] = f'/{namespace}/{e["gz_topic_name"].lstrip("/")}'
        out.append(e)
    fd, path = tempfile.mkstemp(prefix=f'bridge_{namespace or "robot"}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(out, f)
    return path


def robot_nodes(context):
    pkg = get_package_share_directory('trafficbot_gazebo')
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    model = lc('model')
    ns = lc('namespace').strip().strip('/')
    entity = ns or model     # nom du modèle dans Gazebo (lu par la vérité terrain)
    with open(os.path.join(get_package_share_directory('turtlebot3_descriptions'),
                           'urdf', model + '.urdf')) as f:
        robot_desc = f.read()
    spawn_desc = urdf_pour_gazebo(robot_desc, lc('caster_friction').strip(), ns)

    # Dans un namespace, /tf est remappé sur tf : /robotN/tf
    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')] if ns else []
    nodes = [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=ns, output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
            remappings=tf_remap,
        ),
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-name', entity, '-string', spawn_desc,
                       '-x', lc('x'), '-y', lc('y'), '-z', '0.01', '-Y', lc('yaw')],
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            namespace=ns, output='screen',
            parameters=[{'config_file': bridge_robot(pkg, ns), 'use_sim_time': True}],
        ),
    ]
    if lc('ground_truth').lower() == 'true':
        nodes.append(Node(
            package='trafficbot_gazebo', executable='ground_truth_detector.py',
            namespace=ns, output='screen',
            parameters=[{'use_sim_time': True, 'robot_model': entity}],
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='',
                              description="Namespace du robot (robot1, robot2...) ; '' : aucun"),
        DeclareLaunchArgument('model', default_value='turtlebot3_burger_pi_cam',
                              description='URDF de turtlebot3_descriptions (sans .urdf)'),
        DeclareLaunchArgument('ground_truth', default_value='true',
                              description='Détecteur vérité terrain pour ce robot'),
        DeclareLaunchArgument('caster_friction', default_value='0.01',
                              description="Frottement du patin arrière ('' : URDF tel quel)"),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=robot_nodes),
    ])
