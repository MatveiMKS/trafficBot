#!/usr/bin/env python3
"""Génère worlds/couloir_ferme.sdf : un couloir droit fermé, pour tester le demi-tour seul.

Usage : python3 scripts/gen_couloir.py   (depuis trafficbot_gazebo/, sans dépendance)

Vue de dessus (mètres) : couloir de la largeur de la route du circuit (60 cm) le long
de l'axe x, murs de 25 cm comme dans le circuit (mêmes fonctions que gen_circuit.py),
fermé aux deux bouts.

   y=+0.30  ┌───────────────────────────────┐
            │                         ●──>  │   ● départ conseillé : (2.2, 0), cap +x,
   y=-0.30  └───────────────────────────────┘     essieu à 20 cm du mur du fond
           x=0                              x=2.4
"""

import os

from gen_circuit import (H, K, WALL_COLOR, WALL_HEIGHT, WALL_THICKNESS, junction_walls,
                         straight_edges, straight_walls)

LONGUEUR = 1.2 * K
SPAWN = (round(LONGUEUR - 0.2, 3), 0.0, 0.0)          # x, y, yaw


def build_world():
    p0, p1 = (0.0, 0.0), (LONGUEUR, 0.0)
    murs = straight_walls('couloir', p0, p1)
    # bouts fermés : mêmes murs que les côtés sans sortie des intersections
    murs += [w for w in junction_walls('fond', (LONGUEUR - H, 0.0), ['east'])]
    murs += [w for w in junction_walls('entree', (H, 0.0), ['west'])]
    lignes = straight_edges('couloir', p0, p1)
    cx = LONGUEUR / 2
    return f"""<?xml version="1.0"?>
<!-- Généré par scripts/gen_couloir.py : modifier le script, pas ce fichier. -->
<sdf version="1.6">
  <world name="couloir_ferme">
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
        <pose>{cx:.2f} 0 3.0 0 1.5707 0</pose>
      </camera>
    </gui>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        </collision>
        <visual name="floor">
          <geometry><plane><normal>0 0 1</normal><size>{LONGUEUR + 1:.1f} 2</size></plane></geometry>
          <material>
            <ambient>0.12 0.12 0.12 1</ambient>
            <diffuse>0.12 0.12 0.12 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular>
          </material>
        </visual>
      </link>
    </model>
    <model name="couloir_lines">
      <static>true</static>
      <link name="link">{''.join(lignes)}
      </link>
    </model>
    <!-- Murs (hauteur {WALL_HEIGHT} m, épaisseur {WALL_THICKNESS} m, couleur {WALL_COLOR}) -->
    <model name="couloir_walls">
      <static>true</static>
      <link name="link">{''.join(murs)}
      </link>
    </model>
  </world>
</sdf>
"""


if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, '..', 'worlds', 'couloir_ferme.sdf')
    with open(out, 'w') as f:
        f.write(build_world())
    print(f'Écrit : {os.path.normpath(out)}  (spawn conseillé : x={SPAWN[0]} y={SPAWN[1]} yaw={SPAWN[2]})')
