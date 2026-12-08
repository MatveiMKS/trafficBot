"""Publisher de fausses entrées pour tester le behavior tree sans caméra ni Gazebo.

    ros2 run trafficbot_decision fake_detections

Tape une commande puis Entrée :

    stop                     panneau stop proche pendant 1,5 s
    sens_interdit [g|c|d]    sens interdit à gauche, au centre ou à droite de l'image
    interdit_gauche          panneau d'interdiction de tourner à gauche
    interdit_droite          panneau d'interdiction de tourner à droite
    feu_rouge / feu_vert     feu vu de près (la couleur vient du topic du feu)
    <panneau> loin           même chose, mais petit dans l'image (ne doit pas arrêter)
    rouge / orange / vert    publie l'état sur /traffic_light/state (répété à 2 Hz)
    feu muet                 arrête de publier l'état du feu
    mur                      faux /scan avec un mur à 20 cm pendant 2 s
    inter on / inter off     arrivée / sortie d'intersection
    ouv [g,c,d | aucune]     ouvertures du couloir sur /traffic/openings (ex. ouv g,d)
    aide                     rappelle cette liste
"""

import math
import sys
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

PANNEAUX = ('stop', 'sens_interdit', 'interdit_gauche', 'interdit_droite', 'feu_rouge', 'feu_vert')
POSITIONS = {'g': 0.15, 'c': 0.5, 'd': 0.85}


class FakeDetections(Node):

    def __init__(self):
        super().__init__('fake_detections')
        self.declare_parameter('image_width', 320)
        self.declare_parameter('image_height', 320)
        self.declare_parameter('publier_scan', True)   # mettre à false avec Gazebo

        self.pub_det = self.create_publisher(Detection2DArray, '/traffic/detections', 10)
        self.pub_feu = self.create_publisher(String, '/traffic_light/state', 10)
        self.pub_inter = self.create_publisher(Bool, '/traffic/at_intersection', 10)
        self.pub_scan = self.create_publisher(LaserScan, '/scan', 10)
        self.pub_ouv = self.create_publisher(String, '/traffic/openings', 10)

        self.verrou = threading.Lock()
        self.actives = []          # (classe, cx, cote_px, t_fin)
        self.t_fin_mur = 0.0
        self.etat_feu = None       # répété à 2 Hz, comme le feu simulé

        self.create_timer(0.5, self.publier_feu)

        self.create_timer(0.1, self.publier)   # 10 Hz, comme une caméra lente
        threading.Thread(target=self.lire_clavier, daemon=True).start()
        print(__doc__)

    def maintenant(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def lire_clavier(self):
        for ligne in sys.stdin:
            mots = ligne.split()
            if mots:
                self.commande(mots)

    def commande(self, mots):
        t = self.maintenant()
        nom = mots[0]
        w = self.get_parameter('image_width').value
        if nom in PANNEAUX:
            cx = 0.5
            cote = 0.25 * w            # boîte de 25 % de la largeur : proche
            for m in mots[1:]:
                if m in POSITIONS:
                    cx = POSITIONS[m]
                elif m == 'loin':
                    cote = 0.08 * w    # 8 % : loin
            with self.verrou:
                self.actives.append((nom, cx, cote, t + 1.5))
            print(f'-> {nom} (cx={cx}, {"loin" if cote < 0.2 * w else "proche"})')
        elif nom in ('rouge', 'orange', 'vert'):
            self.etat_feu = nom
            self.publier_feu()
            print(f'-> feu {nom}')
        elif nom == 'feu' and len(mots) > 1 and mots[1] == 'muet':
            self.etat_feu = None
            print('-> feu muet')
        elif nom == 'mur':
            self.t_fin_mur = t + 2.0
            print('-> mur à 20 cm pendant 2 s')
        elif nom == 'inter' and len(mots) > 1:
            self.pub_inter.publish(Bool(data=mots[1] == 'on'))
            print(f'-> intersection {mots[1]}')
        elif nom == 'ouv' and len(mots) > 1:
            noms = {'g': 'gauche', 'c': 'tout_droit', 'd': 'droite'}
            ouv = [] if mots[1] == 'aucune' else [noms[x] for x in mots[1].split(',') if x in noms]
            self.pub_ouv.publish(String(data=','.join(ouv)))
            print(f'-> ouvertures : {ouv or "aucune"}')
        else:
            print(__doc__)

    def publier_feu(self):
        if self.etat_feu is not None:
            self.pub_feu.publish(String(data=self.etat_feu))

    def publier(self):
        t = self.maintenant()
        w = self.get_parameter('image_width').value
        h = self.get_parameter('image_height').value

        msg = Detection2DArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        with self.verrou:
            self.actives = [a for a in self.actives if a[3] > t]
            actives = list(self.actives)
        for classe, cx, cote, _ in actives:
            d = Detection2D()
            d.header = msg.header
            d.bbox.center.position.x = cx * w
            d.bbox.center.position.y = 0.4 * h
            d.bbox.size_x = cote
            d.bbox.size_y = cote
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = classe
            hyp.hypothesis.score = 0.9
            d.results.append(hyp)
            msg.detections.append(d)
        self.pub_det.publish(msg)

        if self.get_parameter('publier_scan').value:
            self.pub_scan.publish(self.faux_scan(0.2 if t < self.t_fin_mur else 2.0))

    def faux_scan(self, distance):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'base_scan'
        scan.angle_min = 0.0
        scan.angle_increment = math.radians(1.0)
        scan.angle_max = math.radians(359.0)
        scan.range_min = 0.12
        scan.range_max = 3.5
        scan.ranges = [distance] * 360
        return scan


def main(args=None):
    rclpy.init(args=args)
    node = FakeDetections()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
