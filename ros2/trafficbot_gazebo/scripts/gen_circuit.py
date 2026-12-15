#!/usr/bin/env python3
"""Génère worlds/circuit.sdf : sol, murs latéraux, intersections, panneaux, feu.

Usage : python3 scripts/gen_circuit.py   (depuis trafficbot_gazebo/, sans dépendance)
Les modèles de panneaux viennent de scripts/gen_signs.py (dossier models/).

Plan du circuit v2 (mètres, vue de dessus, le robot tourne dans le sens trigo) :

   y=2.4    ╭──────────J2──────────╮      J2 : feu (venant de l'est, de l'autre côté),
            │           │          │           interdit_droite (venant du sud)
   y=1.2    │           J3────┤mur │      J3 : sens_interdit à l'entrée de la voie est
            │           │          │
   y=0      ╰─────●────J1──────────╯      J1 : stop + interdit_gauche (venant de l'ouest),
           x=0   1.0   2.0        4.0           interdit_droite (venant du nord)

   ● départ du robot : (1.0, 0), cap +x

Murs (#26) : la route est bordée de murs de 25 cm des deux côtés (suivi de couloir
par LiDAR, à 18,2 cm du sol), ouverts aux intersections, fermés au bout de la voie
est. Les lignes au sol restent en décor.

Panneaux et feu : fixés contre la face intérieure du mur de droite, au-dessus du
robot (bas du panneau à 22 cm, robot haut de 19 cm). Ils débordent de 10 cm sur le
couloir : aucun mur ne les cache à la caméra (13 cm) et le LiDAR passe dessous.
Les panneaux sont avant l'intersection ; le feu est de l'autre côté (après le bord
opposé), pour rester visible du robot arrêté à l'entrée de l'intersection.
"""

import math
import os

ROAD_HALF_WIDTH = 0.15   # route de 30 cm (Burger : 14 cm de large)
LINE_WIDTH = 0.02        # ruban de 19-20 mm
LINE_HEIGHT = 0.002
ARC_STEPS = 16           # segments par quart de cercle
H = ROAD_HALF_WIDTH
WALL_THICKNESS = 0.02    # carton
WALL_HEIGHT = 0.25       # 22 à 25 cm (#26) : LiDAR du Burger à 18,2 cm du sol
WALL_COLOR = '0.62 0.47 0.30 1'
# Centre de la face des panneaux à 10 cm du centre de la route : la face (10 cm de
# large) va de 5 cm à 15 cm, son bord touche la face intérieure du mur.
SIGN_LATERAL = 0.10

# Intersections : centre et côtés sans sortie (bordés d'une ligne et d'un mur)
JUNCTIONS = {
    'J1': {'center': (2.0, 0.0), 'closed': ['south']},
    'J2': {'center': (2.0, 2.4), 'closed': ['north']},
    'J3': {'center': (2.0, 1.2), 'closed': ['west']},
}

# Lignes droites de la ligne centrale, s'arrêtant au bord des intersections
STRAIGHTS = {
    'bas_ouest': ((0.5, 0.0), (2.0 - H, 0.0)),
    'bas_est': ((2.0 + H, 0.0), (3.5, 0.0)),
    'droite': ((4.0, 0.5), (4.0, 1.9)),
    'haut_est': ((3.5, 2.4), (2.0 + H, 2.4)),
    'haut_ouest': ((2.0 - H, 2.4), (0.5, 2.4)),
    'gauche': ((0.0, 1.9), (0.0, 0.5)),
    'milieu_sud': ((2.0, H), (2.0, 1.2 - H)),
    'milieu_nord': ((2.0, 1.2 + H), (2.0, 2.4 - H)),
    'voie_est': ((2.0 + H, 1.2), (3.0, 1.2)),     # voie fermée, en sens interdit
}
# nom : (centre, rayon, angle départ, angle fin) en degrés, sens trigo
ARCS = {
    'virage_se': ((3.5, 0.5), 0.5, -90.0, 0.0),
    'virage_ne': ((3.5, 1.9), 0.5, 0.0, 90.0),
    'virage_no': ((0.5, 1.9), 0.5, 90.0, 180.0),
    'virage_so': ((0.5, 0.5), 0.5, 180.0, 270.0),
}
# Murs isolés (en plus des murs latéraux) : fin de la voie est
WALLS = {
    'mur_voie_est': {'center': (3.0 + WALL_THICKNESS / 2, 1.2),
                     'size': (WALL_THICKNESS, 2 * (H + WALL_THICKNESS), WALL_HEIGHT)},
}

# Panneaux : (modèle, intersection, direction de déplacement du robot qui arrive,
#             recul le long de la route en m)
# Le panneau est fixé au mur de droite, face au robot. Recul >= 0 : avant
# l'intersection. Recul < 0 : de l'autre côté de l'intersection, à |recul| m après
# son bord (comme un feu de l'autre côté du carrefour) : le robot arrêté à l'entrée
# le voit encore. Le feu de J2 est juste après le coin (centre 4 cm après le bord,
# la moitié de sa largeur) ; la décision s'arrête à distance_arret_feu (0,50 m) de
# lui, avant l'intersection, car plus près son haut sort de l'image.
SIGNS = [
    ('sign_interdit_gauche', 'J1', (1, 0), 0.25),
    ('sign_stop', 'J1', (1, 0), 0.06),
    ('sign_interdit_droite', 'J1', (0, -1), 0.06),
    ('traffic_light', 'J2', (-1, 0), -0.04),
    ('sign_interdit_droite', 'J2', (0, 1), 0.06),
]
# Sens interdit : dans l'intersection J3, côté voie est, au-dessus du robot,
# tourné vers le nord-ouest pour être vu de face par le robot qui descend la voie
# du milieu. Placé en deçà du mur est de la voie du milieu (x < 2,15), qui sinon
# en cacherait le bas à la caméra.
EXTRA_SIGNS = [
    ('sign_sens_interdit', (2.12, 1.27), math.radians(135)),
]
# Approches sans panneau « de face » mais utiles au dataset : le sens interdit de J3
# est vu en descendant la voie du milieu (vers le sud).
DATASET_EXTRA_APPROACHES = [('J3', (0, -1))]
TRAFFIC_LIGHT_STATE = 'rouge'   # feu allumé au démarrage
SPAWN = (1.0, 0.0, 0.0)          # x, y, yaw

GROUND_CENTER = (2.0, 1.2)
GROUND_SIZE = (5.6, 4.2)


def line_box(name, p0, p1, extend=0.0):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    length = math.hypot(dx, dy) + extend
    yaw = math.atan2(dy, dx)
    cx, cy = (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2
    z = LINE_HEIGHT / 2 + 0.0005
    return f"""
        <visual name="{name}">
          <pose>{cx:.4f} {cy:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>
          <geometry><box><size>{length:.4f} {LINE_WIDTH} {LINE_HEIGHT}</size></box></geometry>
          <material>
            <ambient>0.95 0.95 0.95 1</ambient>
            <diffuse>0.95 0.95 0.95 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>"""


def straight_edges(name, p0, p1):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    n = math.hypot(dx, dy)
    nx, ny = -dy / n, dx / n
    out = []
    for side, s in (('l', 1), ('r', -1)):
        a = (p0[0] + nx * s * H, p0[1] + ny * s * H)
        b = (p1[0] + nx * s * H, p1[1] + ny * s * H)
        out.append(line_box(f'{name}_{side}', a, b, extend=LINE_WIDTH))
    return out


def arc_edges(name, center, radius, a0, a1):
    out = []
    for side, r in (('in', radius - H), ('out', radius + H)):
        pts = []
        for i in range(ARC_STEPS + 1):
            a = math.radians(a0 + (a1 - a0) * i / ARC_STEPS)
            pts.append((center[0] + r * math.cos(a), center[1] + r * math.sin(a)))
        for i in range(ARC_STEPS):
            out.append(line_box(f'{name}_{side}_{i}', pts[i], pts[i + 1], extend=LINE_WIDTH / 2))
    return out


def junction_edges(name, center, closed):
    cx, cy = center
    sides = {
        'east': ((cx + H, cy - H), (cx + H, cy + H)),
        'west': ((cx - H, cy - H), (cx - H, cy + H)),
        'north': ((cx - H, cy + H), (cx + H, cy + H)),
        'south': ((cx - H, cy - H), (cx + H, cy - H)),
    }
    return [line_box(f'{name}_{s}', *sides[s], extend=LINE_WIDTH) for s in closed]


def wall_box(name, p0, p1, extend=0.0):
    """Mur (collision + visuel) dont l'axe va de p0 à p1, prolongé de extend."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    length = math.hypot(dx, dy) + extend
    yaw = math.atan2(dy, dx)
    cx, cy = (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2
    geom = f'<geometry><box><size>{length:.4f} {WALL_THICKNESS} {WALL_HEIGHT}</size></box></geometry>'
    return f"""
        <collision name="{name}_c">
          <pose>{cx:.4f} {cy:.4f} {WALL_HEIGHT / 2:.4f} 0 0 {yaw:.4f}</pose>
          {geom}
        </collision>
        <visual name="{name}_v">
          <pose>{cx:.4f} {cy:.4f} {WALL_HEIGHT / 2:.4f} 0 0 {yaw:.4f}</pose>
          {geom}
          <material><ambient>{WALL_COLOR}</ambient><diffuse>{WALL_COLOR}</diffuse></material>
        </visual>"""


W = H + WALL_THICKNESS / 2      # axe des murs, depuis le centre de la route


def straight_walls(name, p0, p1):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    n = math.hypot(dx, dy)
    nx, ny = -dy / n, dx / n
    out = []
    for side, s in (('l', 1), ('r', -1)):
        a = (p0[0] + nx * s * W, p0[1] + ny * s * W)
        b = (p1[0] + nx * s * W, p1[1] + ny * s * W)
        # prolongé d'une épaisseur : les angles avec les murs voisins sont fermés
        out.append(wall_box(f'mur_{name}_{side}', a, b, extend=WALL_THICKNESS))
    return out


def arc_walls(name, center, radius, a0, a1):
    out = []
    for side, r in (('in', radius - W), ('out', radius + W)):
        pts = []
        for i in range(ARC_STEPS + 1):
            a = math.radians(a0 + (a1 - a0) * i / ARC_STEPS)
            pts.append((center[0] + r * math.cos(a), center[1] + r * math.sin(a)))
        for i in range(ARC_STEPS):
            out.append(wall_box(f'mur_{name}_{side}_{i}', pts[i], pts[i + 1],
                                extend=WALL_THICKNESS))
    return out


def junction_walls(name, center, closed):
    cx, cy = center
    sides = {
        'east': ((cx + W, cy - H), (cx + W, cy + H)),
        'west': ((cx - W, cy - H), (cx - W, cy + H)),
        'north': ((cx - H, cy + W), (cx + H, cy + W)),
        'south': ((cx - H, cy - W), (cx + H, cy - W)),
    }
    return [wall_box(f'mur_{name}_{s}', *sides[s], extend=2 * WALL_THICKNESS) for s in closed]


def sign_pose(junction, travel, back):
    """Pose d'un panneau fixé au mur de droite, face au robot.

    back >= 0 : avant l'intersection ; back < 0 : après son bord opposé.
    """
    cx, cy = JUNCTIONS[junction]['center']
    dx, dy = travel
    rx, ry = dy, -dx                      # droite du robot
    d = H + back if back >= 0 else -(H - back)
    x = cx - dx * d + rx * SIGN_LATERAL
    y = cy - dy * d + ry * SIGN_LATERAL
    yaw = math.atan2(-dy, -dx)            # la face (+X du modèle) regarde le robot
    return x, y, yaw


def include(model, name, x, y, yaw):
    return f"""
    <include>
      <uri>model://{model}</uri>
      <name>{name}</name>
      <pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.4f}</pose>
    </include>"""


def build_world():
    visuals = []
    for name, (p0, p1) in STRAIGHTS.items():
        visuals += straight_edges(name, p0, p1)
    for name, (c, r, a0, a1) in ARCS.items():
        visuals += arc_edges(name, c, r, a0, a1)
    for name, j in JUNCTIONS.items():
        visuals += junction_edges(name, j['center'], j['closed'])

    side_walls = []
    for name, (p0, p1) in STRAIGHTS.items():
        side_walls += straight_walls(name, p0, p1)
    for name, (c, r, a0, a1) in ARCS.items():
        side_walls += arc_walls(name, c, r, a0, a1)
    for name, j in JUNCTIONS.items():
        side_walls += junction_walls(name, j['center'], j['closed'])

    walls = f"""
    <!-- Murs latéraux de la route (suivi de couloir par LiDAR) -->
    <model name="circuit_walls">
      <static>true</static>
      <link name="link">{''.join(side_walls)}
      </link>
    </model>"""
    for name, w in WALLS.items():
        (wx, wy), (sx, sy, sz) = w['center'], w['size']
        walls += f"""
    <model name="{name}">
      <static>true</static>
      <pose>{wx} {wy} {sz / 2} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{WALL_COLOR}</ambient><diffuse>{WALL_COLOR}</diffuse></material>
        </visual>
      </link>
    </model>"""

    signs = ''
    counts = {}
    for model, junction, travel, back in SIGNS:
        x, y, yaw = sign_pose(junction, travel, back)
        if model == 'traffic_light':
            # nom = traffic_light_<J>_<état> : le nœud traffic_light_sim le remplace
            # par le modèle de l'autre état (voir params/traffic_lights.yaml)
            signs += include(f'traffic_light_{TRAFFIC_LIGHT_STATE}',
                             f'traffic_light_{junction}_{TRAFFIC_LIGHT_STATE}', x, y, yaw)
            continue
        counts[model] = counts.get(model, 0) + 1
        name = f'{model}_{junction}'
        if counts[model] > 1:
            name += f'_{counts[model]}'
        signs += include(model, name, x, y, yaw)
    for model, (x, y), yaw in EXTRA_SIGNS:
        signs += include(model, f'{model}_extra', x, y, yaw)

    gx, gy = GROUND_CENTER
    sx, sy = GROUND_SIZE

    return f"""<?xml version="1.0"?>
<!-- Généré par scripts/gen_circuit.py : modifier le script, pas ce fichier. -->
<sdf version="1.6">
  <world name="circuit">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <physics name="1ms" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <scene>
      <ambient>0.95 0.95 0.95 1</ambient>
      <background>0.7 0.75 0.8 1</background>
      <shadows>false</shadows>
    </scene>

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>{gx:.2f} {gy:.2f} 6.5 0 1.5707 0</pose>
      </camera>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <!-- Sol sombre et mat (simule le sol du circuit réel) -->
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        </collision>
        <visual name="floor">
          <pose>{gx:.2f} {gy:.2f} 0 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane></geometry>
          <material>
            <ambient>0.12 0.12 0.12 1</ambient>
            <diffuse>0.12 0.12 0.12 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Lignes de bord (visuel seul, pas de collision) -->
    <model name="circuit_lines">
      <static>true</static>
      <link name="link">{''.join(visuals)}
      </link>
    </model>
{walls}
{signs}
  </world>
</sdf>
"""


def traffic_lights_yaml():
    lines = ['# Généré par scripts/gen_circuit.py : feux du monde, lus par traffic_light_sim.',
             'world: circuit',
             f'initial_state: {TRAFFIC_LIGHT_STATE}',
             'lights:']
    for model, junction, travel, back in SIGNS:
        if model == 'traffic_light':
            x, y, yaw = sign_pose(junction, travel, back)
            lines.append(f'  - {{junction: {junction}, x: {x:.4f}, y: {y:.4f}, yaw: {yaw:.4f}}}')
    return '\n'.join(lines) + '\n'


def dataset_views_yaml():
    """Points de vue pour scripts/dataset_collector.py.

    approaches : arrivée sur une intersection (centre, direction de déplacement) ;
    le robot est placé sur l'axe de la route, avant le bord de l'intersection.
    roads : lignes droites de la ligne centrale, pour des vues sans panneau proche.
    """
    seen, approaches = set(), []
    for _, junction, travel, _ in SIGNS:
        seen.add((junction, tuple(travel)))
    for junction, travel in DATASET_EXTRA_APPROACHES:
        seen.add((junction, tuple(travel)))
    for junction, travel in sorted(seen):
        cx, cy = JUNCTIONS[junction]['center']
        approaches.append(f'  - {{junction: {junction}, x: {cx}, y: {cy}, '
                          f'dx: {travel[0]}, dy: {travel[1]}}}')
    roads = [f'  - {{name: {n}, x0: {p0[0]:.4g}, y0: {p0[1]:.4g}, x1: {p1[0]:.4g}, y1: {p1[1]:.4g}}}'
             for n, (p0, p1) in STRAIGHTS.items()]
    return '\n'.join([
        '# Généré par scripts/gen_circuit.py : points de vue du collecteur de dataset.',
        'world: circuit',
        f'road_half_width: {H}',
        'approaches:', *approaches,
        'roads:', *roads]) + '\n'


if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, '..', 'worlds', 'circuit.sdf')
    with open(out, 'w') as f:
        f.write(build_world())
    with open(os.path.join(here, '..', 'params', 'traffic_lights.yaml'), 'w') as f:
        f.write(traffic_lights_yaml())
    with open(os.path.join(here, '..', 'params', 'dataset_views.yaml'), 'w') as f:
        f.write(dataset_views_yaml())
    print(f'Écrit : {os.path.normpath(out)}  (spawn conseillé : x={SPAWN[0]} y={SPAWN[1]} yaw={SPAWN[2]})')
