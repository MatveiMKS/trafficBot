"""Nœud ROS2 du behavior tree de décision.

Il traduit les messages ROS en appels à `DecisionBT` (arbre.py), tique l'arbre
à 20 Hz et publie les sorties. Il ne touche pas à /cmd_vel : le nœud `cmd_vel_mux`
traduit /decision/state en vitesse (issue 3.1, #9).
"""

import math

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import Bool, Float32, String
from vision_msgs.msg import Detection2DArray

from trafficbot_decision.arbre import DecisionBT
from trafficbot_decision.contexte import Detection, Parametres

try:
    from trafficbot_interfaces.action import UTurn
except ImportError:  # paquet d'interfaces pas encore compilé
    UTurn = None


class DecisionNode(Node):

    def __init__(self):
        super().__init__('decision')

        # --- Paramètres (voir config/decision.yaml) ---
        self.declare_parameter('image_width', 320)
        self.declare_parameter('image_height', 320)
        self.declare_parameter('score_min', 0.5)
        self.declare_parameter('aire_min', 0.02)
        self.declare_parameter('distance_armement', 1.0)
        self.declare_parameter('marge_sans_jonction', 0.15)
        self.declare_parameter('distance_arret_feu', 0.50)
        self.declare_parameter('focale_y', 1.155)   # remplacée par /camera/camera_info
        self.declare_parameter('hauteur_stop', 0.10)
        self.declare_parameter('hauteur_feu', 0.125)
        self.declare_parameter('images_confirmation', 3)
        self.declare_parameter('duree_stop', 3.0)
        self.declare_parameter('delai_grace_stop', 5.0)
        self.declare_parameter('oubli_stop', 1.0)
        self.declare_parameter('distance_mur', 0.35)
        self.declare_parameter('timeout_feu', 2.0)
        self.declare_parameter('source_feu', 'topic')
        self.declare_parameter('images_confirmation_vert', 5)
        self.declare_parameter('delai_impasse', 1.0)
        self.declare_parameter('demi_angle_mur_deg', 20.0)
        self.declare_parameter('preference_branches', ['tout_droit', 'droite', 'gauche'])
        self.declare_parameter('duree_demi_tour_simule', 3.0)
        # Plusieurs robots (nœud flotte) : sans lui, ces branches ne servent jamais
        self.declare_parameter('distance_securite', 0.45)
        self.declare_parameter('distance_reprise', 0.60)
        self.declare_parameter('timeout_flotte', 1.0)

        g = self.get_parameter
        self.fsm = DecisionBT(Parametres(
            score_min=g('score_min').value,
            aire_min=g('aire_min').value,
            distance_armement=g('distance_armement').value,
            marge_sans_jonction=g('marge_sans_jonction').value,
            distance_arret_feu=g('distance_arret_feu').value,
            focale_y=g('focale_y').value,
            hauteur_stop=g('hauteur_stop').value,
            hauteur_feu=g('hauteur_feu').value,
            images_confirmation=g('images_confirmation').value,
            duree_stop=g('duree_stop').value,
            delai_grace_stop=g('delai_grace_stop').value,
            oubli_stop=g('oubli_stop').value,
            distance_mur=g('distance_mur').value,
            timeout_feu=g('timeout_feu').value,
            source_feu=g('source_feu').value,
            images_confirmation_vert=g('images_confirmation_vert').value,
            delai_impasse=g('delai_impasse').value,
            preference_branches=tuple(g('preference_branches').value),
            distance_securite=g('distance_securite').value,
            distance_reprise=g('distance_reprise').value,
            timeout_flotte=g('timeout_flotte').value,
        ))

        # --- Entrées ---
        self.create_subscription(Detection2DArray, 'traffic/detections', self.cb_detections, 10)
        self.create_subscription(String, '/traffic_light/state', self.cb_feu, 10)
        self.create_subscription(LaserScan, 'scan', self.cb_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, 'traffic/at_intersection', self.cb_intersection, 10)
        self.create_subscription(String, 'traffic/openings', self.cb_ouvertures, 10)
        self.create_subscription(Bool, 'traffic/junction_ahead', self.cb_jonction, 10)
        self.create_subscription(Odometry, 'odom', self.cb_odom, 10)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.cb_camera, 10)
        # Autres robots (nœud flotte, simulation à plusieurs robots)
        self.create_subscription(Float32, 'flotte/robot_devant', self.cb_robot_devant, 10)
        self.create_subscription(Bool, 'flotte/ceder',
                                 lambda m: self.fsm.maj_ceder(m.data, self.maintenant()), 10)
        self.create_subscription(Bool, 'flotte/face_a_face',
                                 lambda m: self.fsm.maj_face_a_face(m.data, self.maintenant()), 10)
        self.odom_precedente = None
        self.distance_parcourue = 0.0

        # --- Sorties ---
        # Transient local : un nœud qui démarre plus tard reçoit la dernière valeur.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_etat = self.create_publisher(String, 'decision/state', latched)
        self.pub_branche = self.create_publisher(String, 'traffic/branch_choice', latched)
        self.pub_interdites = self.create_publisher(String, 'traffic/forbidden_branches', latched)
        # Dessin de l'arbre avec l'état de chaque nœud, pour le débogage (Foxglove).
        self.pub_arbre = self.create_publisher(String, 'decision/tree', latched)

        # --- Demi-tour (action implémentée dans l'issue 2.4, #8) ---
        self.client_demi_tour = ActionClient(self, UTurn, 'u_turn') if UTurn else None
        self.t_fin_demi_tour_simule = None

        self.dernieres_interdites = None
        self.publier_etat()
        self.create_timer(0.05, self.cycle)   # 20 Hz, comme le fsm_node du prof
        self.fsm.cycle(self.maintenant())
        self.publier_arbre()
        self.get_logger().info('Behavior tree démarré :\n' + self.fsm.dessin())

    # ------------------------------------------------------------------
    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_robot_devant(self, msg):
        # -1 : aucun robot devant
        d = msg.data if msg.data >= 0.0 else None
        self.fsm.maj_robot_devant(d, self.maintenant())

    def cb_detections(self, msg):
        w = float(self.get_parameter('image_width').value)
        h = float(self.get_parameter('image_height').value)
        detections = []
        for d in msg.detections:
            if not d.results:
                continue
            best = max(d.results, key=lambda r: r.hypothesis.score)
            haut = d.bbox.center.position.y - d.bbox.size_y / 2
            detections.append(Detection(
                classe=best.hypothesis.class_id,
                score=best.hypothesis.score,
                cx=d.bbox.center.position.x / w,
                aire=(d.bbox.size_x * d.bbox.size_y) / (w * h),
                hauteur=d.bbox.size_y / h,
                coupee=haut <= 1.0,           # touche le haut de l'image
            ))
        self.fsm.maj_detections(detections)

    def cb_feu(self, msg):
        self.fsm.maj_feu(msg.data, self.maintenant())

    def cb_scan(self, msg):
        demi_angle = math.radians(self.get_parameter('demi_angle_mur_deg').value)
        distances = []
        for i, r in enumerate(msg.ranges):
            a = math.atan2(math.sin(msg.angle_min + i * msg.angle_increment),
                           math.cos(msg.angle_min + i * msg.angle_increment))
            if abs(a) <= demi_angle and msg.range_min < r < msg.range_max:
                distances.append(r)
        self.fsm.maj_distance_avant(min(distances) if distances else None)

    def cb_jonction(self, msg):
        self.fsm.ctx.maj_jonction_devant(msg.data)

    def cb_odom(self, msg):
        p = msg.pose.pose.position
        if self.odom_precedente is not None:
            self.distance_parcourue += math.hypot(p.x - self.odom_precedente[0],
                                                  p.y - self.odom_precedente[1])
        self.odom_precedente = (p.x, p.y)
        self.fsm.ctx.maj_odometrie(self.distance_parcourue)

    def cb_camera(self, msg):
        # focale verticale rapportée à la hauteur de l'image : indépendante de la
        # résolution, et du redimensionnement en 320 x 320 du détecteur
        if msg.height > 0 and msg.k[4] > 0:
            self.fsm.ctx.p.focale_y = msg.k[4] / msg.height

    def cb_intersection(self, msg):
        self.fsm.maj_intersection(msg.data)

    def cb_ouvertures(self, msg):
        # « gauche,tout_droit » ; chaîne vide = aucune ouverture (cul-de-sac)
        self.fsm.maj_ouvertures([b.strip() for b in msg.data.split(',') if b.strip()])

    # ------------------------------------------------------------------
    def cycle(self):
        t = self.maintenant()

        if self.t_fin_demi_tour_simule is not None and t >= self.t_fin_demi_tour_simule:
            self.t_fin_demi_tour_simule = None
            self.fsm.signaler_demi_tour_fini()

        s = self.fsm.cycle(t)

        # L'état est republié à chaque tick : le mux /cmd_vel s'en sert comme signal
        # de vie et arrête le robot si la décision se tait plus de 0,5 s.
        self.publier_etat()
        if s.transition:
            ancien, nouveau = s.transition
            self.get_logger().info(f'{ancien} -> {nouveau}')
            self.publier_arbre()
        if s.branche_choisie:
            self.get_logger().info(f'Branche choisie : {s.branche_choisie}')
            self.pub_branche.publish(String(data=s.branche_choisie))
        if s.demander_demi_tour:
            self.lancer_demi_tour(t)
        if s.branches_interdites != self.dernieres_interdites:
            self.dernieres_interdites = s.branches_interdites
            self.pub_interdites.publish(String(data=','.join(s.branches_interdites)))

    def publier_etat(self):
        self.pub_etat.publish(String(data=self.fsm.etat))

    def publier_arbre(self):
        self.pub_arbre.publish(String(data=self.fsm.dessin()))

    def lancer_demi_tour(self, t):
        if self.client_demi_tour and self.client_demi_tour.server_is_ready():
            futur = self.client_demi_tour.send_goal_async(UTurn.Goal())
            futur.add_done_callback(self.cb_but_accepte)
        else:
            # Pas encore de serveur (#8) : on simule une manœuvre de durée fixe.
            duree = self.get_parameter('duree_demi_tour_simule').value
            self.get_logger().warn(f'Pas de serveur /u_turn, demi-tour simulé ({duree} s)')
            self.t_fin_demi_tour_simule = t + duree

    def cb_but_accepte(self, futur):
        handle = futur.result()
        if not handle.accepted:
            self.get_logger().error('Demi-tour refusé par le serveur')
            self.fsm.signaler_demi_tour_fini()
            return
        handle.get_result_async().add_done_callback(
            lambda _: self.fsm.signaler_demi_tour_fini())


def main(args=None):
    rclpy.init(args=args)
    node = DecisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
