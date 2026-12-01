#!/usr/bin/env python3
"""Feu tricolore simulé : change d'état de temps en temps et le publie.

- Alterne rouge / vert avec une durée tirée au hasard entre <état>_min et
  <état>_max secondes de temps simulé (use_sim_time, horloge /clock de Gazebo).
- Dans Gazebo, le feu de l'intersection J est le modèle traffic_light_<J>_<état>.
- Publie l'état sur /traffic_light/state (std_msgs/String : rouge | vert) à 2 Hz,
  comme le fera le vrai feu connecté. L'état publié est celui que Gazebo affiche
  réellement : il ne change qu'une fois le nouveau modèle présent et l'ancien retiré.

Synchronisation avec Gazebo par réconciliation, dans un thread à part pour ne
jamais bloquer les timers ROS :
  1. lister les modèles du monde (ign model --list) ;
  2. créer le modèle voulu s'il manque, retirer les autres modèles du même feu ;
  3. recommencer jusqu'à ce que la liste corresponde à l'état voulu.
Un appel qui échoue (création, retrait) est donc simplement refait au passage
suivant : le feu ne peut pas rester bloqué. La réponse du service remove ne
suffit pas, il répond « true » même pour un modèle absent.

Les poses des feux viennent de params/traffic_lights.yaml (généré par
scripts/gen_circuit.py).
"""

import math
import random
import subprocess
import threading
import time

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

OTHER = {'rouge': 'vert', 'vert': 'rouge'}
RECONCILE_PERIOD = 0.5    # s (temps réel) entre deux passages tant que Gazebo diffère
IDLE_CHECK_PERIOD = 5.0   # s (temps réel) entre deux vérifications quand tout est à jour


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

        self.lock = threading.Lock()
        self.wanted = cfg['initial_state']      # état demandé à Gazebo
        self.shown = cfg['initial_state']       # état confirmé dans Gazebo, publié
        self.wake = threading.Event()
        self.next_switch = None                 # fixé à la première horloge reçue

        self.pub = self.create_publisher(String, '/traffic_light/state', 10)
        self.create_timer(0.5, self.publish_state)
        self.create_timer(0.2, self.tick)
        threading.Thread(target=self.sync_loop, daemon=True).start()
        self.get_logger().info(
            f'{len(self.lights)} feu(x), état initial {self.shown}, monde {self.world}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def draw_duration(self, state):
        lo = self.get_parameter(f'{state}_min').value
        hi = self.get_parameter(f'{state}_max').value
        return random.uniform(lo, hi)

    def publish_state(self):
        with self.lock:
            state = self.shown
        self.pub.publish(String(data=state))

    def tick(self):
        t = self.now()
        if t <= 0.0:
            return                              # pas encore d'horloge simulée
        with self.lock:
            if self.next_switch is None:
                self.next_switch = t + self.draw_duration(self.shown)
                return
            # on n'enchaîne pas un changement tant que le précédent n'est pas affiché
            if self.wanted != self.shown or t < self.next_switch:
                return
            self.wanted = OTHER[self.shown]
        self.wake.set()

    # ---------------------------------------------------------------- thread Gazebo
    def sync_loop(self):
        while rclpy.ok():
            self.wake.clear()       # avant de lire `wanted` : un réveil pendant le passage n'est pas perdu
            with self.lock:
                wanted = self.wanted
            done = self.reconcile(wanted)
            if done:
                with self.lock:
                    changed = self.shown != wanted
                    self.shown = wanted
                    if changed:
                        self.next_switch = self.now() + self.draw_duration(wanted)
                if changed:
                    self.publish_state()
                    self.get_logger().info(f'feu -> {wanted}')
            self.wake.wait(IDLE_CHECK_PERIOD if done else RECONCILE_PERIOD)

    def reconcile(self, wanted):
        """Un passage de réconciliation. Renvoie True si Gazebo affiche `wanted`."""
        models = self.list_models()
        if models is None:
            return False
        in_sync = True
        for light in self.lights:
            prefix = f'traffic_light_{light["junction"]}_'
            target = prefix + wanted
            if target not in models:
                in_sync = False
                if not self.create(light, target):
                    continue        # on ne retire pas l'ancien sans le nouveau
            for name in models:
                if name.startswith(prefix) and name != target:
                    in_sync = False
                    self.remove(name)
        return in_sync

    def run(self, cmd):
        try:
            return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout
        except (subprocess.TimeoutExpired, OSError) as e:
            self.get_logger().warn(f'{cmd[0]} {cmd[1]} : {e}')
            return None

    def list_models(self):
        out = self.run(['ign', 'model', '--list'])     # monde en cours (un seul)
        if out is None or 'Available models' not in out:
            return None                         # Gazebo pas prêt
        return {line.strip()[2:] for line in out.splitlines()
                if line.strip().startswith('- ')}

    def service(self, service, reqtype, req):
        out = self.run(['ign', 'service', '-s', f'/world/{self.world}/{service}',
                        '--reqtype', reqtype, '--reptype', 'ignition.msgs.Boolean',
                        '--timeout', '2000', '--req', req])
        return out is not None and 'data: true' in out

    def create(self, light, name):
        yaw = light['yaw']
        state = name.rsplit('_', 1)[-1]
        pose = (f'pose {{ position {{ x: {light["x"]} y: {light["y"]} z: 0 }} '
                f'orientation {{ x: 0 y: 0 z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)} }} }}')
        ok = self.service('create', 'ignition.msgs.EntityFactory',
                          f'sdf_filename: "model://traffic_light_{state}" name: "{name}" {pose}')
        if not ok:
            self.get_logger().warn(f'création de {name} impossible, nouvel essai')
        return ok

    def remove(self, name):
        self.service('remove', 'ignition.msgs.Entity', f'name: "{name}" type: MODEL')


def main():
    rclpy.init()
    node = TrafficLightSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:   # second Ctrl+C pendant la fermeture
            pass


if __name__ == '__main__':
    main()
