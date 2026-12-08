#!/usr/bin/env python3
"""Génère worlds/circuit.sdf : sol sombre, lignes de bord, intersections, panneaux, feu.

Usage : python3 scripts/gen_circuit.py   (depuis trafficbot_gazebo/, sans dépendance)
Les modèles de panneaux viennent de scripts/gen_signs.py (dossier models/).

Plan du circuit v2 (mètres, vue de dessus, le robot tourne dans le sens trigo) :

   y=2.4    ╭──────────J2──────────╮      J2 : feu (venant de l'est),
            │           │          │           interdit_droite (venant du sud)
   y=1.2    │           J3────┤mur │      J3 : sens_interdit à l'entrée de la voie est
            │           │          │
   y=0      ╰─────●────J1──────────╯      J1 : stop + interdit_gauche (venant de l'ouest),
           x=0   1.0   2.0        4.0           interdit_droite (venant du nord)

   ● départ du robot : (1.0, 0), cap +x
"""

import math
import os

ROAD_HALF_WIDTH = 0.15   # route de 30 cm (Burger : 14 cm de large)
LINE_WIDTH = 0.02        # ruban de 19-20 mm
LINE_HEIGHT = 0.002
ARC_STEPS = 16           # segments par quart de cercle
H = ROAD_HALF_WIDTH

# Intersections : centre et côtés sans sortie (bordés d'une ligne)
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
WALLS = {
    'mur_voie_est': {'center': (3.05, 1.2), 'size': (0.05, 0.40, 0.25)},
}

# Panneaux : (modèle, intersection, direction de déplacement du robot qui arrive,
#             recul le long de la route en m, décalage latéral en m)
# Le panneau est posé à droite de la route, avant l'intersection, face au robot.
SIGNS = [
    ('sign_interdit_gauche', 'J1', (1, 0), 0.20, 0.07),
    ('sign_stop', 'J1', (1, 0), 0.06, 0.07),
    ('sign_interdit_droite', 'J1', (0, -1), 0.06, 0.07),
    ('traffic_light', 'J2', (-1, 0), 0.06, 0.08),
    ('sign_interdit_droite', 'J2', (0, 1), 0.06, 0.07),
]
# Sens interdit : à l'angle nord-est de J3, tourné vers le nord-ouest pour être
# vu de face par le robot qui descend la voie du milieu avant de tourner.
EXTRA_SIGNS = [
    ('sign_sens_interdit', (2.0 + H + 0.06, 1.2 + H + 0.06), math.radians(135)),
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


def sign_pose(junction, travel, back, lateral):
    """Pose d'un panneau à droite de la route, avant l'intersection, face au robot."""
    cx, cy = JUNCTIONS[junction]['center']
    dx, dy = travel
    rx, ry = dy, -dx                      # droite du robot
    d = H + back
    x = cx - dx * d + rx * (H + lateral)
    y = cy - dy * d + ry * (H + lateral)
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

    walls = ''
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
          <material><ambient>0.7 0.35 0.1 1</ambient><diffuse>0.7 0.35 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>"""

    signs = ''
    counts = {}
    for model, junction, travel, back, lateral in SIGNS:
        x, y, yaw = sign_pose(junction, travel, back, lateral)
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
    for model, junction, travel, back, lateral in SIGNS:
        if model == 'traffic_light':
            x, y, yaw = sign_pose(junction, travel, back, lateral)
            lines.append(f'  - {{junction: {junction}, x: {x:.4f}, y: {y:.4f}, yaw: {yaw:.4f}}}')
    return '\n'.join(lines) + '\n'


def dataset_views_yaml():
    """Points de vue pour scripts/dataset_collector.py.

    approaches : arrivée sur une intersection (centre, direction de déplacement) ;
    le robot est placé sur l'axe de la route, avant le bord de l'intersection.
    roads : lignes droites de la ligne centrale, pour des vues sans panneau proche.
    """
    seen, approaches = set(), []
    for _, junction, travel, _, _ in SIGNS:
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
