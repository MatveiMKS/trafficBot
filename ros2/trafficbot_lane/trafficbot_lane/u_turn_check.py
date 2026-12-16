"""Test du demi-tour seul : envoie un but à /u_turn et vérifie le résultat.

    ros2 run trafficbot_lane u_turn_check
    ros2 run trafficbot_lane u_turn_check --ros-args -p angle:=-3.14159

Mesure, à partir de /odom et /scan :
  - l'angle réellement tourné (odométrie) : 180° ± tolerance_angle_deg ;
  - à l'arrêt, l'angle des murs latéraux (LiDAR) : < tolerance_alignement_deg ;
  - le décalage par rapport au centre du couloir : < tolerance_centrage.
Affiche OK ou ÉCHEC et sort avec le code 0 ou 1 (utilisable dans un script).
"""

import math
import sys
import time
from dataclasses import replace

import rclpy
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from trafficbot_interfaces.action import UTurn
from trafficbot_lane.corridor import Params, analyse, heading_error
from trafficbot_lane.u_turn import UTurnParams
from trafficbot_lane.u_turn_server import cap


class UTurnCheck(Node):

    def __init__(self):
        super().__init__('u_turn_check')
        self.declare_parameter('angle', math.pi)
        self.declare_parameter('attente_serveur', 10.0)        # s
        self.declare_parameter('duree_max', 40.0)              # s
        self.declare_parameter('tolerance_angle_deg', 10.0)    # odométrie (dérive)
        self.declare_parameter('tolerance_alignement_deg', 3.0)
        self.declare_parameter('tolerance_centrage', 0.02)     # m
        self.cap = None
        self.tourne = 0.0
        self.scan = None
        self.t_scan = 0.0
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, qos_profile_sensor_data)
        self.client = ActionClient(self, UTurn, '/u_turn')
        self.dernier_retour = 0.0

    def cb_odom(self, msg):
        c = cap(msg.pose.pose.orientation)
        if self.cap is not None:
            self.tourne += math.remainder(c - self.cap, 2 * math.pi)
        self.cap = c

    def cb_scan(self, msg):
        self.scan = msg
        self.t_scan = time.monotonic()

    def cb_retour(self, msg):
        if time.monotonic() - self.dernier_retour > 0.5:
            self.dernier_retour = time.monotonic()
            self.get_logger().info(
                f'angle restant : {math.degrees(msg.feedback.angle_restant):5.1f}°')

    def attendre(self, futur, duree):
        fin = time.monotonic() + duree
        while rclpy.ok() and not futur.done() and time.monotonic() < fin:
            rclpy.spin_once(self, timeout_sec=0.1)
        return futur.done()

    def lancer(self):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        log = self.get_logger()
        if not self.client.wait_for_server(timeout_sec=g('attente_serveur')):
            log.error('serveur /u_turn introuvable (ros2 run trafficbot_lane u_turn_server)')
            return False
        fin = time.monotonic() + 3.0
        while rclpy.ok() and self.cap is None and time.monotonic() < fin:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.cap is None:
            log.error('pas de /odom')
            return False

        angle = float(g('angle'))
        self.tourne = 0.0
        but = UTurn.Goal()
        but.angle = angle
        log.info(f'but envoyé : {math.degrees(angle):+.0f}°')
        t0 = time.monotonic()
        futur = self.client.send_goal_async(but, feedback_callback=self.cb_retour)
        if not self.attendre(futur, 5.0) or not futur.result().accepted:
            log.error('but refusé')
            return False
        futur = futur.result().get_result_async()
        if not self.attendre(futur, g('duree_max')):
            log.error('pas de résultat dans le délai')
            return False
        res = futur.result().result
        duree = time.monotonic() - t0
        log.info(f'résultat : success={res.success}, « {res.message} » en {duree:.1f} s')

        # quelques scans pris à l'arrêt
        t_fin = time.monotonic()
        while rclpy.ok() and time.monotonic() - t_fin < 1.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        ok = res.success
        ecart = abs(math.degrees(self.tourne - angle))
        ok_angle = ecart <= g('tolerance_angle_deg')
        log.info(f'angle tourné (odométrie) : {math.degrees(self.tourne):+.1f}° '
                 f"(écart {ecart:.1f}°) {'OK' if ok_angle else 'ÉCHEC'}")
        ok &= ok_angle
        if self.scan is not None and self.t_scan > t_fin:
            # même secteur que l'alignement du serveur : le mur du fond reste hors champ
            p = replace(Params(), fit_half_deg=UTurnParams().fit_half_deg_alignement)
            an = analyse(self.scan, p)
            c = heading_error(an)
            if c is None:
                log.info('alignement : pas de mur latéral vu, non vérifié')
            else:
                ok_c = abs(math.degrees(c)) <= g('tolerance_alignement_deg')
                log.info(f'alignement sur les murs : {math.degrees(c):+.1f}° '
                         f"{'OK' if ok_c else 'ÉCHEC'}")
                ok &= ok_c
            if an.a_left is not None and an.a_right is not None:
                dec = (an.d_left - an.d_right) / 2
                ok_d = abs(dec) <= g('tolerance_centrage')
                log.info(f'décalage au centre : {100 * dec:+.1f} cm '
                         f"(gauche {100 * an.d_left:.1f} cm, droite {100 * an.d_right:.1f} cm) "
                         f"{'OK' if ok_d else 'ÉCHEC'}")
                ok &= ok_d
        else:
            log.warn('pas de scan après la manœuvre : alignement non vérifié')
        log.info('DEMI-TOUR OK' if ok else 'DEMI-TOUR EN ÉCHEC')
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = UTurnCheck()
    ok = False
    try:
        ok = node.lancer()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
