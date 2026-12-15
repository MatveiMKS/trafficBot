"""Nœud ROS2 d'arbitrage de /cmd_vel (issue 3.1, #9).

Seul publieur de /cmd_vel. Selon l'action du behavior tree (/decision/state), il
recopie /cmd_vel/corridor (suivi de couloir), /cmd_vel/u_turn (demi-tour) ou
publie une vitesse nulle. La logique est dans `mux.py` (sans ROS).
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from trafficbot_decision.mux import (
    ARRET, CORRIDOR, U_TURN, Commande, Mux, ParametresMux,
)

TOPIC_U_TURN = '/cmd_vel/u_turn'


class CmdVelMuxNode(Node):

    def __init__(self):
        super().__init__('cmd_vel_mux')

        # --- Paramètres (voir config/cmd_vel_mux.yaml) ---
        self.declare_parameter('frequence', 20.0)
        self.declare_parameter('timeout_etat', 0.5)
        self.declare_parameter('timeout_source', 0.5)
        self.declare_parameter('demi_tour_simule', True)
        self.declare_parameter('vitesse_demi_tour_simule', 1.047)

        g = self.get_parameter
        self.mux = Mux(ParametresMux(
            timeout_etat=g('timeout_etat').value,
            timeout_source=g('timeout_source').value,
            demi_tour_simule=g('demi_tour_simule').value,
            vitesse_demi_tour_simule=g('vitesse_demi_tour_simule').value,
        ))

        # --- Entrées ---
        # Même QoS que le publieur du behavior tree : on reçoit le dernier état au démarrage.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/decision/state', self.cb_etat, latched)
        self.create_subscription(Twist, '/cmd_vel/corridor',
                                 lambda m: self.cb_commande(CORRIDOR, m), 10)
        self.create_subscription(Twist, TOPIC_U_TURN,
                                 lambda m: self.cb_commande(U_TURN, m), 10)

        # --- Sorties ---
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_source = self.create_publisher(String, '/cmd_vel_mux/source', latched)
        self.derniere_raison = None

        self.publier(ARRET, 'demarrage')
        self.create_timer(1.0 / g('frequence').value, self.cycle)
        self.get_logger().info('Mux /cmd_vel démarré')

    # ------------------------------------------------------------------
    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_etat(self, msg):
        if self.mux.maj_etat(msg.data, self.maintenant()):
            self.cycle()   # changement d'action : on applique tout de suite (arrêt au stop)

    def cb_commande(self, source, msg):
        self.mux.maj_commande(source, Commande(msg.linear.x, msg.angular.z), self.maintenant())

    # ------------------------------------------------------------------
    def cycle(self):
        serveur_u_turn = self.count_publishers(TOPIC_U_TURN) > 0
        commande, raison = self.mux.calculer(self.maintenant(), serveur_u_turn)
        self.publier(commande, raison)

    def publier(self, commande, raison):
        msg = Twist()
        msg.linear.x = float(commande.lineaire)
        msg.angular.z = float(commande.angulaire)
        self.pub_cmd.publish(msg)
        if raison != self.derniere_raison:
            if self.derniere_raison is not None:
                self.get_logger().info(f'{self.derniere_raison} -> {raison}')
            self.derniere_raison = raison
            self.pub_source.publish(String(data=raison))


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMuxNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publier(ARRET, 'arret_noeud')   # ne pas laisser le robot rouler
        except Exception:  # contexte déjà fermé par le Ctrl+C
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
