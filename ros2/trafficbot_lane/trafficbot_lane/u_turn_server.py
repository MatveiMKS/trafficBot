"""Serveur de l'action de demi-tour /u_turn (#8, issue 2.4).

Action : /u_turn (trafficbot_interfaces/action/UTurn)
  but      angle (rad, 180° par défaut ; négatif : sens horaire)
  retour   angle_restant (rad), à chaque cycle
  résultat success, message (bilan : angle tourné, alignement, décalage)
Entrées : /odom (nav_msgs/Odometry), /scan (sensor_msgs/LaserScan).
Sortie : /cmd_vel (geometry_msgs/Twist), seulement pendant une manœuvre, à 20 Hz.
  Remappé sur /cmd_vel/u_turn quand le mux est lancé (launch/u_turn.launch.py).

Un seul demi-tour à la fois : un deuxième but est refusé. Annulable. La logique
(dégagement, rotation à l'odométrie, alignement et recentrage au LiDAR) est dans
trafficbot_lane/u_turn.py.
"""

import math
import threading

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from trafficbot_interfaces.action import UTurn as UTurnAction
from trafficbot_lane.corridor import Params
from trafficbot_lane.u_turn import ANNULE, UTurn, UTurnParams

CORRIDOR = Params()
U_TURN = UTurnParams()
CHAMPS_U_TURN = [k for k in vars(U_TURN) if k != 'corridor']


def cap(q):
    """Lacet (rad) d'un quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class UTurnServer(Node):

    def __init__(self):
        super().__init__('u_turn_server')
        for name in CHAMPS_U_TURN:
            self.declare_parameter(name, getattr(U_TURN, name))
        # mêmes noms que corridor_follower : l'analyse des murs est la même
        for name, default in vars(CORRIDOR).items():
            self.declare_parameter(name, default)
        self.declare_parameter('frequence', 20.0)

        self.verrou = threading.Lock()
        self.pose = None
        self.scan = None
        self.scan_id = 0
        self.actif = None    # (goal_handle, manœuvre, événement de fin)

        cb = ReentrantCallbackGroup()
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10, callback_group=cb)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, qos_profile_sensor_data,
                                 callback_group=cb)
        self.serveur = ActionServer(
            self, UTurnAction, '/u_turn',
            execute_callback=self.executer,
            goal_callback=self.cb_but,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb)
        self.create_timer(1.0 / self.get_parameter('frequence').value, self.cycle,
                          callback_group=cb)
        self.get_logger().info('serveur /u_turn prêt')

    # ------------------------------------------------------------------
    def lire_params(self):
        g = self.get_parameter
        corridor = Params(**{k: g(k).value for k in vars(CORRIDOR)})
        return UTurnParams(corridor=corridor, **{k: g(k).value for k in CHAMPS_U_TURN})

    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_odom(self, msg):
        p = msg.pose.pose
        with self.verrou:
            self.pose = (p.position.x, p.position.y, cap(p.orientation))

    def cb_scan(self, msg):
        with self.verrou:
            self.scan = msg
            self.scan_id += 1

    def cb_but(self, but):
        with self.verrou:
            if self.actif is not None:
                self.get_logger().warn('demi-tour déjà en cours : but refusé')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------
    def executer(self, goal_handle):
        angle = float(goal_handle.request.angle)
        self.get_logger().info(f'demi-tour demandé : {math.degrees(angle):+.0f}°')
        manoeuvre = UTurn(angle, self.lire_params(), log=self.get_logger().info)
        fin = threading.Event()
        with self.verrou:
            self.actif = (goal_handle, manoeuvre, fin)
        # la manœuvre avance dans cycle() ; on attend sa fin
        while not fin.wait(0.1):
            if not rclpy.ok():
                manoeuvre.annuler()
                break
        with self.verrou:
            self.actif = None
        self.arreter()

        resultat = UTurnAction.Result()
        resultat.success = manoeuvre.succes
        resultat.message = manoeuvre.message
        if manoeuvre.phase == ANNULE:
            goal_handle.canceled()
        elif manoeuvre.succes:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        log = self.get_logger().info if manoeuvre.succes else self.get_logger().error
        log(manoeuvre.message)
        return resultat

    def cycle(self):
        with self.verrou:
            if self.actif is None:
                return
            goal_handle, manoeuvre, fin = self.actif
            pose, scan, scan_id = self.pose, self.scan, self.scan_id
        if goal_handle.is_cancel_requested:
            manoeuvre.annuler()
        v, w = manoeuvre.step(self.maintenant(), pose, scan, scan_id)
        if manoeuvre.fini:
            self.arreter()
            fin.set()
            return
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.pub_cmd.publish(cmd)
        retour = UTurnAction.Feedback()
        retour.angle_restant = float(manoeuvre.angle_restant)
        goal_handle.publish_feedback(retour)

    def arreter(self):
        self.pub_cmd.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = UTurnServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.arreter()
        except Exception:  # contexte déjà fermé par le Ctrl+C
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
