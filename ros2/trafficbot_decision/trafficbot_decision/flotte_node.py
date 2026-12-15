"""Nœud ROS2 de coordination des robots (simulation à plusieurs robots).

Lit la pose de chaque robot dans Gazebo (/gazebo/pose_info, comme le détecteur
vérité terrain) et l'action de son behavior tree (/<robot>/decision/state), puis
publie pour chaque robot, à 20 Hz :

    /<robot>/flotte/robot_devant  std_msgs/Float32  distance au robot devant (m), -1 si aucun
    /<robot>/flotte/ceder         std_msgs/Bool     intersection réservée par un autre robot
    /<robot>/flotte/face_a_face   std_msgs/Bool     face à face : à ce robot de faire demi-tour
    /flotte/reservations          std_msgs/String   « J1:robot1,J2:robot2 » (débogage)

Toute la logique est dans `flotte.py` (sans ROS). Sur les vrais robots, les poses
viendraient de la localisation de chaque robot ; en simulation, Gazebo les donne.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, String
from tf2_msgs.msg import TFMessage

from trafficbot_decision.flotte import Flotte, ParametresFlotte, Pose


def cap_depuis_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FlotteNode(Node):

    def __init__(self):
        super().__init__('flotte')
        p = self.declare_parameter
        p('robots', ['robot1', 'robot2'])
        # intersections du circuit (scripts/gen_circuit.py, JUNCTIONS)
        p('carrefours', ['J1', 'J2', 'J3'])
        p('carrefours_x', [2.0, 2.0, 2.0])
        p('carrefours_y', [0.0, 2.4, 1.2])
        p('cone_devant_deg', 35.0)
        p('portee_devant', 1.0)
        p('rayon_approche', 0.50)
        p('rayon_interieur', 0.25)
        p('portee_face_a_face', 0.8)
        p('frequence', 20.0)
        p('timeout_pose', 1.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        noms, xs, ys = g('carrefours'), g('carrefours_x'), g('carrefours_y')
        if not (len(noms) == len(xs) == len(ys)):
            raise ValueError('carrefours, carrefours_x et carrefours_y : même longueur')
        self.robots = list(g('robots'))
        self.flotte = Flotte(self.robots, ParametresFlotte(
            cone_devant_deg=g('cone_devant_deg'),
            portee_devant=g('portee_devant'),
            rayon_approche=g('rayon_approche'),
            rayon_interieur=g('rayon_interieur'),
            portee_face_a_face=g('portee_face_a_face'),
            carrefours={n: (x, y) for n, x, y in zip(noms, xs, ys)},
        ))

        self.poses = {}       # robot -> (Pose, date)
        self.etats = {}       # robot -> action du BT
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, '/gazebo/pose_info', self.cb_poses, 10)
        self.pubs = {}
        for r in self.robots:
            self.create_subscription(String, f'/{r}/decision/state',
                                     lambda m, r=r: self.etats.__setitem__(r, m.data), latched)
            self.pubs[r] = (
                self.create_publisher(Float32, f'/{r}/flotte/robot_devant', 10),
                self.create_publisher(Bool, f'/{r}/flotte/ceder', 10),
                self.create_publisher(Bool, f'/{r}/flotte/face_a_face', 10),
            )
        self.pub_reservations = self.create_publisher(String, '/flotte/reservations', latched)
        self.dernieres_reservations = None
        self.derniers_logs = {}
        self.create_timer(1.0 / g('frequence'), self.cycle)
        self.get_logger().info(f'Flotte : {", ".join(self.robots)} ; carrefours {noms}')

    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_poses(self, msg):
        t = self.maintenant()
        for tf in msg.transforms:
            if tf.child_frame_id in self.robots:
                tr = tf.transform.translation
                self.poses[tf.child_frame_id] = (
                    Pose(tr.x, tr.y, cap_depuis_quaternion(tf.transform.rotation)), t)

    def cycle(self):
        t = self.maintenant()
        timeout = self.get_parameter('timeout_pose').value
        poses = {r: pose for r, (pose, tp) in self.poses.items() if t - tp <= timeout}
        consignes = self.flotte.calculer(poses, self.etats)
        for r, c in consignes.items():
            pub_devant, pub_ceder, pub_face = self.pubs[r]
            pub_devant.publish(Float32(data=-1.0 if c.robot_devant is None
                                       else float(c.robot_devant)))
            pub_ceder.publish(Bool(data=c.ceder))
            pub_face.publish(Bool(data=c.face_a_face))
            resume = (c.ceder, c.face_a_face)
            if resume != self.derniers_logs.get(r, (False, False)):
                self.get_logger().info(
                    f'{r} : céder={c.ceder} face_à_face={c.face_a_face}')
            self.derniers_logs[r] = resume
        texte = ','.join(f'{j}:{r}' for j, r in sorted(self.flotte.reservations.items()))
        if texte != self.dernieres_reservations:
            self.dernieres_reservations = texte
            self.pub_reservations.publish(String(data=texte))


def main(args=None):
    rclpy.init(args=args)
    node = FlotteNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
