# trafficbot_gazebo

Monde Gazebo du circuit trafficBot : route en lignes au sol, trois intersections, panneaux, feu simulé, et spawn du TurtleBot3 Burger Pi Cam (`turtlebot3_burger_pi_cam`). Gazebo Fortress via `ros_gz`, ROS2 Humble.

## Prérequis

- ROS2 Humble, `ros-humble-ros-gz`, Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`)
- Le dépôt du cours cloné et compilé dans le même workspace : [gerald-rocher/Turtlebot3](https://github.com/gerald-rocher/Turtlebot3) (fournit `turtlebot3_descriptions` et `turtlebot3_gazebo`)

## Installation

```bash
cd ~/ros2_ws/src
git clone https://github.com/MatveiMKS/trafficBot.git
cd ~/ros2_ws
colcon build --packages-select trafficbot_gazebo
source install/setup.bash
```

`colcon` trouve le paquet dans `trafficBot/ros2/trafficbot_gazebo`.

## Lancement

```bash
ros2 launch trafficbot_gazebo circuit.launch.py
```

| Argument | Défaut | Rôle |
| --- | --- | --- |
| `gui` | `true` | ouvrir la fenêtre Gazebo (`false` : serveur seul) |
| `x`, `y`, `yaw` | `1.0`, `0.0`, `0.0` | position de départ du robot |
| `model` | `turtlebot3_burger_pi_cam` | URDF de `turtlebot3_descriptions` |
| `traffic_light_sim` | `true` | faire changer le feu (`false` : feu fixe au rouge) |

Topics publiés : `/camera/image_raw` (640 × 480 rgb8, ~30 Hz), `/camera/camera_info`, `/scan`, `/odom`, `/imu`, `/tf`, `/joint_states`, `/clock`, `/traffic_light/state`. Commande : `/cmd_vel`.

Faire bouger le robot à la main :

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Circuit

Boucle de 4 × 2,4 m avec une voie centrale et trois intersections en T. Route de 30 cm, lignes de bord blanches de 2 cm sur sol sombre (comme le ruban adhésif du circuit réel). Le robot part en (1.0, 0), cap +x, et tourne dans le sens trigonométrique.

| Intersection | Arrivée | Panneaux |
| --- | --- | --- |
| J1 (2.0, 0) | de l'ouest | stop + interdit_gauche |
| J1 | du nord | interdit_droite |
| J2 (2.0, 2.4) | de l'est | feu (rouge au démarrage, puis alterne rouge / vert) |
| J2 | du sud | interdit_droite |
| J3 (2.0, 1.2) | voie est, fermée par un mur | sens_interdit |

## Panneaux et feu

Les panneaux font 10 cm et le feu 8 × 12,5 cm, centre à 15 cm du sol (caméra à ~13 cm). Les sources sont les SVG de `signs/` (`feu_rouge.svg` = rouge allumé, `feu_vert.svg` = vert allumé) ; les mêmes fichiers servent à imprimer les panneaux du circuit réel.

Comme interdit_gauche et interdit_droite ne diffèrent que par la flèche, **pas de retournement horizontal en augmentation de données**.

Le feu simulé (`traffic_light_sim.py`, lancé par défaut) alterne rouge et vert avec une durée tirée entre `<état>_min` et `<état>_max` secondes (6 et 12 par défaut), remplace le modèle dans Gazebo et publie l'état sur `/traffic_light/state` (`std_msgs/String` : `rouge` | `vert`), comme le futur feu connecté. L'état publié ne change qu'une fois le modèle remplacé.

## Modifier le circuit ou les panneaux

Les fichiers `worlds/circuit.sdf`, `params/traffic_lights.yaml` et `models/` sont générés : modifier les scripts puis régénérer.

```bash
cd ros2/trafficbot_gazebo
python3 scripts/gen_signs.py     # models/ depuis signs/*.svg (python3-gi, python3-cairo, python3-pil)
python3 scripts/gen_circuit.py   # worlds/circuit.sdf et params/traffic_lights.yaml
```
