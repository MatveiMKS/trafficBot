#!/usr/bin/env python3
"""Détecteur « vérité terrain » pour la simulation.

Remplace le vrai détecteur tant que le modèle de trafficbot-model n'existe pas :
au lieu d'analyser l'image, il lit dans Gazebo la pose exacte du robot et des
panneaux, projette chaque panneau dans l'image de la caméra et publie les boîtes
sur /traffic/detections, au format du vrai détecteur (docs/BEHAVIOR_TREE.md) :

  - vision_msgs/Detection2DArray, une Detection2D par panneau visible ;
  - classe dans results[0].hypothesis.class_id, score 1.0 ;
  - boîte en pixels de l'image d'entrée du détecteur (320 x 320 par défaut) ;
  - Detection2D.id = nom du modèle Gazebo (pour le débogage).

Sources :
  /gazebo/pose_info    poses de tous les modèles (pont de /world/<monde>/pose/info)
  /camera/camera_info  intrinsèques de la caméra, et cadence de publication

Classe d'un modèle, déduite de son nom (voir scripts/gen_circuit.py) :
  sign_<classe>_...          stop, sens_interdit, interdit_gauche, interdit_droite
  traffic_light_<J>_<état>   feu_rouge ou feu_vert, selon le modèle affiché

Un panneau est publié s'il est :
  - devant la caméra et à moins de max_distance (distance caméra -> centre) ;
  - vu de face : angle entre sa normale et la direction de la caméra < max_view_angle_deg ;
  - assez dans l'image : part de la boîte dans l'image >= min_visible ;
  - pas trop caché par un panneau plus proche : recouvrement <= max_occlusion.
Un feu n'est pas publié pendant son changement de couleur, quand l'ancien et le
nouveau modèle coexistent dans Gazebo (quelques images) : la couleur affichée
est alors ambiguë.
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

SIGN_CLASSES = ('stop', 'sens_interdit', 'interdit_gauche', 'interdit_droite')
LIGHT_STATES = {'rouge': 'feu_rouge', 'vert': 'feu_vert'}

# Géométrie des modèles (scripts/gen_signs.py) : (forme, largeur, hauteur) en m
SHAPES = {
    'stop': ('octagon', 0.10, 0.10),
    'sens_interdit': ('disc', 0.10, 0.10),
    'interdit_gauche': ('disc', 0.10, 0.10),
    'interdit_droite': ('disc', 0.10, 0.10),
    'feu_rouge': ('rect', 0.08, 0.1248),
    'feu_vert': ('rect', 0.08, 0.1248),
}


def classify(model_name):
    """Classe du modèle d'après son nom, ou None si ce n'est pas un panneau."""
    if model_name.startswith('traffic_light_'):
        return LIGHT_STATES.get(model_name.rsplit('_', 1)[-1])
    if model_name.startswith('sign_'):
        rest = model_name[len('sign_'):]
        # le plus long d'abord : « sens_interdit » avant un éventuel préfixe plus court
        for cls in sorted(SIGN_CLASSES, key=len, reverse=True):
            if rest == cls or rest.startswith(cls + '_'):
                return cls
    return None


def outline(shape, width, height, steps=24):
    """Contour (latéral, vertical) de la face, centré, en m."""
    if shape == 'rect':
        w, h = width / 2, height / 2
        return [(w, h), (-w, h), (-w, -h), (w, -h)]
    r = width / 2
    if shape == 'octagon':
        r /= math.cos(math.radians(22.5))
        return [(r * math.cos(math.radians(22.5 + 45 * k)),
                 r * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]
    return [(r * math.cos(2 * math.pi * k / steps), r * math.sin(2 * math.pi * k / steps))
            for k in range(steps)]


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def overlap(a, b):
    """Aire de l'intersection de deux boîtes (x0, y0, x1, y1)."""
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    return max(w, 0.0) * max(h, 0.0)


def parse_poses(msg):
    """TFMessage de /gazebo/pose_info -> {nom: (position xyz, matrice de rotation)}.

    Chaque message contient toutes les poses : un feu remplacé disparaît.
    """
    models = {}
    for t in msg.transforms:
        tr, q = t.transform.translation, t.transform.rotation
        models[t.child_frame_id] = (np.array([tr.x, tr.y, tr.z]), quat_to_mat(q))
    return models


def ambiguous_lights(models):
    """Feux dont plusieurs modèles coexistent (changement de couleur en cours).

    traffic_light_sim crée le nouveau modèle avant de retirer l'ancien : les deux
    sont au même endroit et l'image peut encore montrer l'ancien.
    """
    lights = {}
    for name in models:
        if name.startswith('traffic_light_'):
            lights.setdefault(name.rsplit('_', 1)[0], []).append(name)
    return {n for names in lights.values() if len(names) > 1 for n in names}


def project_signs(models, robot, info, camera_offset, sign_center_z, max_distance,
                  max_view_angle_deg, min_visible, max_occlusion):
    """Projette les panneaux visibles dans l'image de la caméra.

    models : sortie de parse_poses ; robot : (position, rotation) du robot ;
    info : sensor_msgs/CameraInfo. Renvoie (panneaux gardés, feux ambigus), chaque
    panneau étant un dict : name, cls, box (x0, y0, x1, y1 en px de l'image caméra),
    dist (m), view_angle_deg, visible (part de la boîte dans l'image), hidden (part
    cachée par des panneaux plus proches). Les feux ambigus ne sont jamais gardés.
    """
    r_pos, r_rot = robot
    cam_pos = r_pos + r_rot @ np.array(camera_offset)
    world_to_cam = r_rot.T          # axes caméra = axes robot
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    W, H = info.width, info.height
    cos_max = math.cos(math.radians(max_view_angle_deg))
    ambiguous = ambiguous_lights(models)

    candidates = []
    for name, (pos, rot) in models.items():
        cls = classify(name)
        if cls is None or name in ambiguous:
            continue
        center = pos + rot @ np.array([0.0, 0.0, sign_center_z])
        to_cam = cam_pos - center
        dist = float(np.linalg.norm(to_cam))
        if dist > max_distance or dist < 1e-6:
            continue
        normal = rot @ np.array([1.0, 0.0, 0.0])    # la face regarde +X du modèle
        cos_view = float(normal @ to_cam) / dist
        if cos_view < cos_max:
            continue                                  # vu de dos ou trop de biais
        lateral = rot @ np.array([0.0, 1.0, 0.0])
        vertical = rot @ np.array([0.0, 0.0, 1.0])
        shape, w, h = SHAPES[cls]
        us, vs = [], []
        for (a, b) in outline(shape, w, h):
            pc = world_to_cam @ (center + a * lateral + b * vertical - cam_pos)
            if pc[0] < 0.02:                          # derrière l'objectif
                break
            us.append(cx - fx * pc[1] / pc[0])
            vs.append(cy - fy * pc[2] / pc[0])
        else:
            full = (min(us), min(vs), max(us), max(vs))
            area = (full[2] - full[0]) * (full[3] - full[1])
            box = (max(full[0], 0.0), max(full[1], 0.0), min(full[2], W), min(full[3], H))
            if box[2] <= box[0] or box[3] <= box[1] or area <= 0:
                continue
            visible = (box[2] - box[0]) * (box[3] - box[1]) / area
            if visible < min_visible:
                continue
            candidates.append({
                'name': name, 'cls': cls, 'box': box, 'dist': dist,
                'view_angle_deg': math.degrees(math.acos(max(-1.0, min(1.0, cos_view)))),
                'visible': visible})

    # occlusion : du plus proche au plus loin
    candidates.sort(key=lambda s: (s['dist'], s['name']))
    kept = []
    for s in candidates:
        box = s['box']
        area = (box[2] - box[0]) * (box[3] - box[1])
        s['hidden'] = min(1.0, sum(overlap(box, k['box']) for k in kept) / area)
        if s['hidden'] <= max_occlusion:
            kept.append(s)
    return kept, ambiguous


class GroundTruthDetector(Node):

    def __init__(self):
        super().__init__('ground_truth_detector')
        p = self.declare_parameter
        p('robot_model', 'turtlebot3_burger_pi_cam')
        # caméra dans le repère du robot (base_footprint), d'après l'URDF du prof :
        # même orientation que le robot (X devant, Y à gauche, Z en haut)
        p('camera_offset', [0.0836, 0.0, 0.129])
        p('sign_center_z', 0.27)       # centre de la face (scripts/gen_signs.py)
        p('max_distance', 1.0)
        p('max_view_angle_deg', 75.0)
        p('min_visible', 0.5)
        p('max_occlusion', 0.6)
        p('min_box_px', 4.0)
        # image d'entrée du détecteur : 'stretch' (redimensionnement simple) ou
        # 'letterbox' (bandes pour garder les proportions), comme preprocess.py
        p('input_width', 320)
        p('input_height', 320)
        p('input_mode', 'stretch')

        self.models = {}        # nom -> (position xyz, matrice de rotation)
        self.pub = self.create_publisher(Detection2DArray, '/traffic/detections', 10)
        self.create_subscription(TFMessage, '/gazebo/pose_info', self.on_poses, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera, 10)
        self.get_logger().info('détecteur vérité terrain prêt')

    def prm(self, name):
        return self.get_parameter(name).value

    def on_poses(self, msg):
        self.models = parse_poses(msg)

    def on_camera(self, info):
        out = Detection2DArray()
        out.header = info.header
        robot = self.models.get(self.prm('robot_model'))
        if robot is None:
            self.pub.publish(out)
            return
        min_px = self.prm('min_box_px')
        for name, cls, box in self.detect(robot, info):
            det = self.to_msg(info, name, cls, box)
            if det.bbox.size_x >= min_px and det.bbox.size_y >= min_px:
                out.detections.append(det)
        self.pub.publish(out)

    def detect(self, robot, info):
        signs, _ = project_signs(
            self.models, robot, info,
            camera_offset=self.prm('camera_offset'),
            sign_center_z=self.prm('sign_center_z'),
            max_distance=self.prm('max_distance'),
            max_view_angle_deg=self.prm('max_view_angle_deg'),
            min_visible=self.prm('min_visible'),
            max_occlusion=self.prm('max_occlusion'))
        return [(s['name'], s['cls'], s['box']) for s in signs]

    def to_msg(self, info, name, cls, box):
        """Boîte dans l'image caméra -> boîte dans l'image d'entrée du détecteur."""
        iw, ih = self.prm('input_width'), self.prm('input_height')
        sx, sy = iw / info.width, ih / info.height
        ox = oy = 0.0
        if self.prm('input_mode') == 'letterbox':
            s = min(sx, sy)
            ox, oy = (iw - info.width * s) / 2, (ih - info.height * s) / 2
            sx = sy = s
        x0, y0, x1, y1 = box[0] * sx + ox, box[1] * sy + oy, box[2] * sx + ox, box[3] * sy + oy

        det = Detection2D()
        det.header = info.header
        det.id = name
        det.bbox.center.position.x = (x0 + x1) / 2
        det.bbox.center.position.y = (y0 + y1) / 2
        det.bbox.size_x = x1 - x0
        det.bbox.size_y = y1 - y0
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = cls
        hyp.hypothesis.score = 1.0
        det.results.append(hyp)
        return det


def main():
    rclpy.init()
    node = GroundTruthDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
