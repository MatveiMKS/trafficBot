#!/usr/bin/env python3
"""Feu tricolore simulé : change d'état de temps en temps et le publie.

- Alterne rouge / vert avec une durée tirée au hasard entre <état>_min et
  <état>_max secondes (paramètres ROS).
- Dans Gazebo, remplace le modèle traffic_light_<J>_<ancien> par
  traffic_light_<J>_<nouveau> (services create / remove du monde, via la CLI ign).
- Publie l'état sur /traffic_light/state (std_msgs/String : rouge | vert) à 2 Hz,
  comme le fera le vrai feu connecté. L'état publié ne change qu'une fois le
  modèle remplacé dans Gazebo, pour que l'image et le topic restent d'accord.

Les poses des feux viennent de params/traffic_lights.yaml (généré par
scripts/gen_circuit.py).
"""

import math
import random
import subprocess

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

OTHER = {'rouge': 'vert', 'vert': 'rouge'}


class TrafficLightSim(Node):

    def __init__(self):
        super().__init__('traffic_light_sim')
        self.declare_parameter('lights_file', '')
        for state in OTHER:
            self.declare_parameter(f'{state}_min', 6.0)
            self.declare_parameter(f'{state}_max', 12.0)

        with open(self.get_parameter('lights_file').value) as f:
            cfg = yaml.safe_load(f)
        self.world = cfg['world']
        self.lights = cfg['lights']
        self.state = cfg['initial_state']

        self.pub = self.create_publisher(String, '/traffic_light/state', 10)
        self.create_timer(0.5, self.publish_state)
        self.next_switch = self.now() + self.draw_duration(self.state)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(
            f'{len(self.lights)} feu(x), état initial {self.state}, monde {self.world}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def draw_duration(self, state):
        lo = self.get_parameter(f'{state}_min').value
        hi = self.get_parameter(f'{state}_max').value
        return random.uniform(lo, hi)

    def publish_state(self):
        self.pub.publish(String(data=self.state))

    def tick(self):
        if self.now() < self.next_switch:
            return
        new = OTHER[self.state]
        if all(self.swap(light, self.state, new) for light in self.lights):
            self.state = new
            self.publish_state()
            self.get_logger().info(f'feu -> {new}')
            self.next_switch = self.now() + self.draw_duration(new)
        else:
            self.next_switch = self.now() + 1.0   # Gazebo pas prêt : on réessaie

    def gz_service(self, service, reqtype, req):
        cmd = ['ign', 'service', '-s', f'/world/{self.world}/{service}',
               '--reqtype', reqtype, '--reptype', 'ignition.msgs.Boolean',
               '--timeout', '2000', '--req', req]
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout
        except subprocess.TimeoutExpired:
            return False
        return 'data: true' in out

    def swap(self, light, old, new):
        j = light['junction']
        yaw = light['yaw']
        pose = (f'pose {{ position {{ x: {light["x"]} y: {light["y"]} z: 0 }} '
                f'orientation {{ x: 0 y: 0 z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)} }} }}')
        # créer le nouveau avant de retirer l'ancien : pas d'image sans feu
        created = self.gz_service(
            'create', 'ignition.msgs.EntityFactory',
            f'sdf_filename: "model://traffic_light_{new}" name: "traffic_light_{j}_{new}" {pose}')
        if not created:
            self.get_logger().warn(f'création du feu {j} ({new}) impossible')
            return False
        self.gz_service('remove', 'ignition.msgs.Entity',
                        f'name: "traffic_light_{j}_{old}" type: MODEL')
        return True


def main():
    rclpy.init()
    node = TrafficLightSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
