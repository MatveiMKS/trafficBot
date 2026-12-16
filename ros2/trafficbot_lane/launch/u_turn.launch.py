"""Serveur de l'action de demi-tour /u_turn.

    ros2 launch trafficbot_lane u_turn.launch.py                       # robot réel, avec le mux
    ros2 launch trafficbot_lane u_turn.launch.py use_sim_time:=true    # Gazebo, avec le mux
    ros2 launch trafficbot_lane u_turn.launch.py cmd_vel:=/cmd_vel     # seul, sans le mux

Par défaut, la commande part sur /cmd_vel/u_turn : le mux (cmd_vel_mux) la recopie
sur /cmd_vel quand le behavior tree est en DEMI_TOUR. Pour tester le demi-tour seul,
sans mux, cmd_vel:=/cmd_vel.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('trafficbot_lane'), 'config', 'u_turn.yaml')
    cmd_vel = LaunchConfiguration('cmd_vel')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cmd_vel', default_value='/cmd_vel/u_turn',
                              description='Topic de commande (/cmd_vel sans le mux)'),
        Node(
            package='trafficbot_lane',
            executable='u_turn_server',
            name='u_turn_server',
            output='screen',
            parameters=[config, {'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
            remappings=[('/cmd_vel', cmd_vel)],
        ),
    ])
