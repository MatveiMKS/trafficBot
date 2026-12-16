#!/usr/bin/env python3
"""Génère un dataset de panneaux annoté automatiquement depuis Gazebo (ticket #23).

Pour chaque image :
  1. tire un point de vue : arrivée sur une intersection (distance, décalage latéral
     et cap aléatoires) ou position quelconque sur une ligne droite ;
  2. change parfois l'éclairage (intensité et direction du soleil) ;
  3. téléporte le robot (service set_pose de Gazebo) et attend que l'image soit
     rendue après la téléportation ;
  4. calcule les boîtes par projection des panneaux (même calcul que le détecteur
     vérité terrain, avec des seuils adaptés au dataset) ;
  5. écrit l'image, ses labels YOLO et une ligne de métadonnées par boîte.

Une image n'est jamais prise pendant un changement de couleur du feu : on attend
que l'ensemble des modèles de feu soit stable depuis `light_stable_s`. Une image
où un feu est coupé au bord (lampes peut-être hors champ) est aussi rejetée.

Sortie (out_dir) :
  images/000001.png       image caméra brute (640 x 480)
  labels/000001.txt       une ligne par panneau : classe cx cy w h (normalisés 0-1)
  meta.csv                une ligne par boîte : distance, angle de vue, part visible...
  data.yaml               noms des classes, format YOLO (Ultralytics)
  previews/000001.png     une image sur `preview_every`, boîtes dessinées

Les coordonnées normalisées ne dépendent pas de la taille de l'image : le
redimensionnement en 320 x 320 (preprocess.py) se fait à l'entraînement.
Pas de retournement horizontal : interdit_gauche et interdit_droite ne diffèrent
que par la flèche.
"""

import csv
import math
import os
import random
import subprocess
import threading
import time

import numpy as np
import rclpy
import yaml
from PIL import Image as PILImage
from PIL import ImageDraw
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

# installé dans le même dossier que ce script (lib/trafficbot_gazebo)
from ground_truth_detector import parse_poses, project_signs

CLASSES = ['stop', 'sens_interdit', 'interdit_gauche', 'interdit_droite',
           'feu_rouge', 'feu_vert']
COLORS = {'stop': (255, 60, 60), 'sens_interdit': (255, 160, 0),
          'interdit_gauche': (0, 200, 255), 'interdit_droite': (180, 90, 255),
          'feu_rouge': (255, 0, 160), 'feu_vert': (0, 255, 90)}
META_FIELDS = ['image', 'class_id', 'class', 'cx', 'cy', 'w', 'h',
               'x0_px', 'y0_px', 'x1_px', 'y1_px', 'w_px', 'h_px',
               'distance_m', 'view_angle_deg', 'visible', 'hidden', 'model',
               'view', 'junction', 'robot_x', 'robot_y', 'robot_yaw_deg', 'sun_intensity']


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class DatasetCollector(Node):

    def __init__(self):
        super().__init__('dataset_collector')
        p = self.declare_parameter
        p('views_file', '')
        p('out_dir', os.path.expanduser('~/trafficbot_dataset/' + time.strftime('%Y%m%d_%H%M%S')))
        p('n_images', 500)
        p('seed', 0)
        p('road_ratio', 0.15)           # part des vues prises sur les lignes droites
        # m avant le bord de l'intersection ; en dessous d'environ 0,45 m, le panneau
        # d'approche (à 22 cm du centre de la route) est sorti du champ de la caméra
        p('dist_min', 0.45)
        p('dist_max', 1.4)
        p('lateral_jitter', 0.12)       # m, de part et d'autre de l'axe (route de 60 cm)
        p('yaw_jitter_deg', 15.0)
        p('light_every', 5)             # nouvel éclairage toutes les N images (0 : jamais)
        p('sun_min', 0.35)
        p('sun_max', 1.0)
        p('settle_s', 0.4)              # temps simulé après téléportation
        p('light_stable_s', 0.5)        # temps simulé sans changement de feu
        p('preview_every', 10)
        p('robot_model', 'turtlebot3_burger_pi_cam')
        # seuils des labels : tout panneau reconnaissable dans l'image est annoté
        p('camera_offset', [0.0836, 0.0, 0.129])
        p('sign_center_z', 0.27)       # centre de la face (scripts/gen_signs.py)
        p('max_distance', 3.0)
        p('max_view_angle_deg', 80.0)
        # un panneau reconnaissable mais non annoté apprendrait au modèle que c'est du
        # fond : on annote aussi les panneaux coupés au bord ou en partie cachés.
        # Le recouvrement est mesuré sur les boîtes, il surestime la partie cachée.
        p('min_visible', 0.2)
        p('max_occlusion', 0.8)
        p('min_box_px', 6.0)            # px de l'image caméra
        # la classe d'un feu se lit sur ses lampes : un feu coupé au bord de l'image
        # peut ne montrer que son boîtier. Image rejetée si un feu est visible à moins
        # de min_visible_light (et plus de min_visible).
        p('min_visible_light', 0.6)

        with open(self.prm('views_file')) as f:
            views = yaml.safe_load(f)
        self.world = views['world']
        self.half_width = views['road_half_width']
        self.roads = views['roads']
        self.approaches = [self.with_max_dist(a) for a in views['approaches']]
        # classes vues depuis chaque approche, pour équilibrer le tirage
        self.approach_classes = [set() for _ in self.approaches]
        self.counts = {c: 0 for c in CLASSES}
        self.rng = random.Random(self.prm('seed'))

        self.lock = threading.Lock()
        self.models = {}
        self.lights_key = None
        self.lights_changed_at = 0.0
        self.info = None
        self.frame = None               # dernière image (msg)

        self.create_subscription(TFMessage, '/gazebo/pose_info', self.on_poses, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 10)
        self.done = threading.Event()
        threading.Thread(target=self.run, daemon=True).start()

    def prm(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ abonnements
    def on_poses(self, msg):
        models = parse_poses(msg)
        key = frozenset(n for n in models if n.startswith('traffic_light_'))
        t = stamp_s(msg.transforms[0].header) if msg.transforms else self.now()
        with self.lock:
            if key != self.lights_key:
                self.lights_key = key
                self.lights_changed_at = t
            self.models = models

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        with self.lock:
            self.frame = msg

    # ------------------------------------------------------------------ points de vue
    def with_max_dist(self, a):
        """Distance maximale = longueur de la ligne droite qui mène à l'intersection."""
        ex = a['x'] - a['dx'] * self.half_width
        ey = a['y'] - a['dy'] * self.half_width
        length = self.prm('dist_max')
        for r in self.roads:
            for (x, y), (ox, oy) in (((r['x1'], r['y1']), (r['x0'], r['y0'])),
                                     ((r['x0'], r['y0']), (r['x1'], r['y1']))):
                if abs(x - ex) < 1e-3 and abs(y - ey) < 1e-3:
                    length = min(length, math.hypot(x - ox, y - oy))
        return dict(a, max_dist=length)

    def draw_view(self):
        jit = self.prm('lateral_jitter')
        dyaw = math.radians(self.prm('yaw_jitter_deg'))
        if self.rng.random() < self.prm('road_ratio'):
            r = self.rng.choice(self.roads)
            t = self.rng.random()
            x = r['x0'] + t * (r['x1'] - r['x0'])
            y = r['y0'] + t * (r['y1'] - r['y0'])
            heading = math.atan2(r['y1'] - r['y0'], r['x1'] - r['x0'])
            if self.rng.random() < 0.5:
                heading += math.pi
            junction = ''
            view = 'route_' + r['name']
        else:
            k = self.pick_approach()
            a = self.approaches[k]
            d = self.rng.uniform(self.prm('dist_min'), max(self.prm('dist_min'), a['max_dist']))
            x = a['x'] - a['dx'] * (self.half_width + d)
            y = a['y'] - a['dy'] * (self.half_width + d)
            heading = math.atan2(a['dy'], a['dx'])
            junction = a['junction']
            view = f'approche_{k}'
        lat = self.rng.uniform(-jit, jit)
        x += -math.sin(heading) * lat
        y += math.cos(heading) * lat
        yaw = heading + self.rng.uniform(-dyaw, dyaw)
        return x, y, yaw, view, junction

    def pick_approach(self):
        """Tirage pondéré : favorise les approches qui montrent les classes rares.

        Poids d'une approche = 1 / (1 + effectif de la classe la plus rare qu'elle
        a déjà montrée). Une approche encore jamais tirée a le poids maximal.
        """
        weights = []
        for seen in self.approach_classes:
            rarest = min((self.counts[c] for c in seen), default=0)
            weights.append(1.0 / (1.0 + rarest))
        return self.rng.choices(range(len(self.approaches)), weights=weights)[0]

    # ------------------------------------------------------------------ Gazebo
    def ign(self, service, reqtype, req):
        cmd = ['ign', 'service', '-s', f'/world/{self.world}/{service}',
               '--reqtype', reqtype, '--reptype', 'ignition.msgs.Boolean',
               '--timeout', '2000', '--req', req]
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout
        except subprocess.TimeoutExpired:
            return False
        return 'data: true' in out

    def teleport(self, x, y, yaw):
        return self.ign('set_pose', 'ignition.msgs.Pose',
                        f'name: "{self.prm("robot_model")}" '
                        f'position {{ x: {x} y: {y} z: 0.005 }} '
                        f'orientation {{ x: 0 y: 0 z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)} }}')

    def random_light(self):
        k = self.rng.uniform(self.prm('sun_min'), self.prm('sun_max'))
        az = self.rng.uniform(0, 2 * math.pi)
        el = math.radians(self.rng.uniform(35, 85))
        dx, dy, dz = -math.cos(el) * math.cos(az), -math.cos(el) * math.sin(az), -math.sin(el)
        ok = self.ign('light_config', 'ignition.msgs.Light',
                      f'name: "sun" type: DIRECTIONAL cast_shadows: false '
                      f'diffuse {{ r: {k} g: {k} b: {k} a: 1 }} '
                      f'specular {{ r: 0.1 g: 0.1 b: 0.1 a: 1 }} '
                      f'direction {{ x: {dx} y: {dy} z: {dz} }}')
        return k if ok else None

    # ------------------------------------------------------------------ capture
    def wait_frame(self, x, y, t_request, timeout=8.0):
        """Première image rendue après la téléportation, avec poses stables.

        Renvoie (image, poses, info) ou None si le délai est dépassé.
        """
        settle = self.prm('settle_s')
        stable = self.prm('light_stable_s')
        robot_name = self.prm('robot_model')
        deadline = time.time() + timeout
        while time.time() < deadline and rclpy.ok():
            time.sleep(0.02)
            with self.lock:
                frame, models = self.frame, self.models
                changed_at, info = self.lights_changed_at, self.info
            if frame is None or info is None or robot_name not in models:
                continue
            t_img = stamp_s(frame.header)
            if t_img < t_request + settle or t_img < changed_at + stable:
                continue
            pos = models[robot_name][0]
            if math.hypot(pos[0] - x, pos[1] - y) > 0.03:
                continue                          # la téléportation n'est pas encore vue
            return frame, models, info
        return None

    def run(self):
        while rclpy.ok() and (self.info is None or not self.models):
            time.sleep(0.2)                       # attendre Gazebo
        out = self.prm('out_dir')
        for sub in ('images', 'labels', 'previews'):
            os.makedirs(os.path.join(out, sub), exist_ok=True)
        with open(os.path.join(out, 'data.yaml'), 'w') as f:
            yaml.safe_dump({'path': out, 'train': 'images', 'val': 'images',
                            'nc': len(CLASSES), 'names': CLASSES}, f, allow_unicode=True)
        meta_f = open(os.path.join(out, 'meta.csv'), 'w', newline='')
        meta = csv.DictWriter(meta_f, fieldnames=META_FIELDS)
        meta.writeheader()

        n_total = self.prm('n_images')
        counts = self.counts
        empty = 0
        sun = 0.9
        i = 0
        t0 = time.time()
        self.get_logger().info(f'génération de {n_total} images dans {out}')
        while i < n_total and rclpy.ok():
            every = self.prm('light_every')
            if every and i % every == 0:
                sun = self.random_light() or sun
            x, y, yaw, view, junction = self.draw_view()
            t_request = self.now()
            if not self.teleport(x, y, yaw):
                self.get_logger().warn('téléportation refusée, nouvel essai')
                continue
            got = self.wait_frame(x, y, t_request)
            if got is None:
                self.get_logger().warn('pas d\'image stable après téléportation, nouvel essai')
                continue
            frame, models, info = got
            signs, ambiguous = self.label(models, info)
            if ambiguous:
                continue                          # feu en train de changer : on refait
            if any(s['cls'].startswith('feu_') and s['visible'] < self.prm('min_visible_light')
                   for s in signs):
                continue                          # feu coupé : couleur illisible, on refait

            i += 1
            name = f'{i:06d}'
            img = PILImage.frombytes('RGB', (frame.width, frame.height), bytes(frame.data))
            img.save(os.path.join(out, 'images', name + '.png'))
            W, H = frame.width, frame.height
            robot = models[self.prm('robot_model')]
            r_yaw = math.degrees(math.atan2(robot[1][1, 0], robot[1][0, 0]))
            lines = []
            for s in signs:
                x0, y0, x1, y1 = s['box']
                cid = CLASSES.index(s['cls'])
                cx, cy, w, h = (x0 + x1) / 2 / W, (y0 + y1) / 2 / H, (x1 - x0) / W, (y1 - y0) / H
                lines.append(f'{cid} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}')
                counts[s['cls']] += 1
                meta.writerow({
                    'image': name, 'class_id': cid, 'class': s['cls'],
                    'cx': f'{cx:.6f}', 'cy': f'{cy:.6f}', 'w': f'{w:.6f}', 'h': f'{h:.6f}',
                    'x0_px': f'{x0:.1f}', 'y0_px': f'{y0:.1f}', 'x1_px': f'{x1:.1f}',
                    'y1_px': f'{y1:.1f}', 'w_px': f'{x1 - x0:.1f}', 'h_px': f'{y1 - y0:.1f}',
                    'distance_m': f'{s["dist"]:.3f}',
                    'view_angle_deg': f'{s["view_angle_deg"]:.1f}',
                    'visible': f'{s["visible"]:.3f}', 'hidden': f'{s["hidden"]:.3f}',
                    'model': s['name'], 'view': view, 'junction': junction,
                    'robot_x': f'{robot[0][0]:.3f}', 'robot_y': f'{robot[0][1]:.3f}',
                    'robot_yaw_deg': f'{r_yaw:.1f}', 'sun_intensity': f'{sun:.2f}'})
            if not signs:
                empty += 1
            if view.startswith('approche_'):
                self.approach_classes[int(view.split('_')[1])].update(s['cls'] for s in signs)
            with open(os.path.join(out, 'labels', name + '.txt'), 'w') as f:
                f.write('\n'.join(lines) + ('\n' if lines else ''))
            meta_f.flush()

            pe = self.prm('preview_every')
            if pe and i % pe == 0:
                self.preview(img, signs).save(os.path.join(out, 'previews', name + '.png'))
            if i % 50 == 0 or i == n_total:
                rate = i / (time.time() - t0)
                self.get_logger().info(
                    f'{i}/{n_total} images ({rate:.1f}/s), sans panneau : {empty}, '
                    + ', '.join(f'{c}: {n}' for c, n in counts.items()))

        meta_f.close()
        self.get_logger().info(f'terminé : {out}')
        self.done.set()

    def label(self, models, info):
        robot = models[self.prm('robot_model')]
        signs, ambiguous = project_signs(
            models, robot, info,
            camera_offset=self.prm('camera_offset'),
            sign_center_z=self.prm('sign_center_z'),
            max_distance=self.prm('max_distance'),
            max_view_angle_deg=self.prm('max_view_angle_deg'),
            min_visible=self.prm('min_visible'),
            max_occlusion=self.prm('max_occlusion'))
        min_px = self.prm('min_box_px')
        signs = [s for s in signs
                 if s['box'][2] - s['box'][0] >= min_px and s['box'][3] - s['box'][1] >= min_px]
        return signs, ambiguous

    @staticmethod
    def preview(img, signs):
        img = img.copy()
        d = ImageDraw.Draw(img)
        for s in signs:
            c = COLORS[s['cls']]
            d.rectangle(s['box'], outline=c, width=2)
            d.text((s['box'][0], s['box'][3] + 2), f'{s["cls"]} {s["dist"]:.2f}m', fill=c)
        return img


def main():
    rclpy.init()
    node = DatasetCollector()
    try:
        while rclpy.ok() and not node.done.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
