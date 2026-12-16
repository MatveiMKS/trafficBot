"""Nœud de suivi de couloir par LiDAR (#5).

Entrées : /scan (sensor_msgs/LaserScan), /traffic/branch_choice (std_msgs/String :
gauche | tout_droit | droite, publié par la décision à l'entrée d'une intersection),
/odom (cap, pour mesurer la rotation vers une branche).
Sorties :
  /cmd_vel                  geometry_msgs/Twist : PID sur l'écart aux murs
  /traffic/at_intersection  std_msgs/Bool, à chaque scan : vrai quand une ouverture
                            latérale est vue
  /traffic/openings         std_msgs/String, transient local, à chaque changement :
                            branches ouvertes parmi gauche, tout_droit, droite,
                            séparées par des virgules ; chaîne vide en cul-de-sac

Les ouvertures passent par un anti-rebond (debounce scans identiques), puis par une
stabilisation (settle_scans) : at_intersection et openings ne sont publiés qu'une fois
les ouvertures inchangées, la seconde ouverture d'un T apparaissant après la première. Calcul dans trafficbot_lane/corridor.py.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from trafficbot_lane.corridor import (Analysis, Debounce, IntersectionSettle, Params, Pid,
                                      TurnState, analyse, command)

PARAMS = Params()


class CorridorFollower(Node):

    def __init__(self):
        super().__init__('corridor_follower')
        for name, default in vars(PARAMS).items():
            self.declare_parameter(name, default)
        self.declare_parameter('debounce', 2)       # scans identiques avant de changer
        self.declare_parameter('enabled', True)     # false : analyse et publie sans bouger
        self.p = self.read_params()
        self.pid = Pid(self.p.kp, self.p.ki, self.p.kd, self.p.max_angular)
        self.turn = TurnState()
        self.was_at_inter = False
        self.latched = False
        self.free_scans = 0
        self.settle = IntersectionSettle(self.p.settle_scans)
        n = self.get_parameter('debounce').value
        self.left = Debounce(n)
        self.right = Debounce(n)
        self.front = Debounce(n, initial=True)
        self.diag = Debounce(n, initial=True)
        self.junction = Debounce(n)
        self.last_t = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_inter = self.create_publisher(Bool, '/traffic/at_intersection', 10)
        # entrée d'intersection juste devant : la décision s'y arrête (stop, feu)
        self.pub_junction = self.create_publisher(Bool, '/traffic/junction_ahead', 10)
        self.pub_open = self.create_publisher(String, '/traffic/openings', latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/traffic/branch_choice', self.on_choice, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.get_logger().info('suivi de couloir prêt')

    def read_params(self):
        return Params(**{k: self.get_parameter(k).value for k in vars(PARAMS)})

    def on_choice(self, msg):
        self.turn.choice = msg.data.strip()
        self.get_logger().info(f'branche demandée : "{self.turn.choice}"')

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.turn.yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                                1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def on_scan(self, scan):
        raw = analyse(scan, self.p)
        # L'anti-rebond ne concerne que ce qui est publié (intersection, ouvertures).
        # La commande utilise les murs fiables de ce scan (a_left / a_right), sinon
        # elle braquerait vers une ouverture pas encore confirmée.
        an = Analysis(raw.d_left, raw.d_right, self.left(raw.left_open),
                      self.right(raw.right_open), self.front(raw.front_open),
                      raw.front_min, raw.front_max, raw.a_left, raw.a_right,
                      self.diag(raw.diag_open), raw.front_blind,
                      self.junction(raw.junction_ahead), raw.gap_left, raw.gap_right)

        t = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t

        # Publié seulement quand les ouvertures sont stables : en entrant dans un T,
        # la seconde ouverture apparaît environ 0,5 s après la première.
        at_inter, openings = self.settle.update(an.at_intersection, ','.join(an.openings))
        # Pendant et après la rotation vers une branche, les ouvertures changent (le
        # robot tourne au milieu du carrefour) : at_intersection reste vrai jusqu'à la
        # vraie sortie de l'intersection (au moins exit_scans scans sans ouverture),
        # sinon la décision verrait une nouvelle intersection et republierait le
        # choix : le robot pivoterait une seconde fois.
        if self.turn.turning:
            self.latched, self.free_scans = True, 0
        if self.latched:
            self.free_scans = 0 if an.at_intersection else self.free_scans + 1
            if self.free_scans >= self.p.exit_scans:
                self.latched = False
                self.settle.published = None          # republier les ouvertures actuelles
            else:
                at_inter, openings = True, None
        self.pub_inter.publish(Bool(data=at_inter))
        self.pub_junction.publish(Bool(data=an.junction_ahead))
        if self.was_at_inter and not at_inter:
            self.turn.choice = ''                     # intersection passée : choix périmé
        self.was_at_inter = at_inter
        if openings is not None:
            self.pub_open.publish(String(data=openings))
            self.get_logger().info(
                f'ouvertures : "{openings}"' + (' (intersection)' if at_inter else ''))

        cmd = Twist()
        if self.get_parameter('enabled').value:
            v, w = command(an, self.pid, dt, self.p, self.turn)
            cmd.linear.x, cmd.angular.z = v, w
        self.pub_cmd.publish(cmd)

    def stop(self):
        self.pub_cmd.publish(Twist())


def main():
    rclpy.init()
    node = CorridorFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
