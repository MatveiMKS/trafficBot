# trafficbot_gazebo

Monde Gazebo du circuit trafficBot : route bordée de murs (suivi de couloir par LiDAR), trois intersections, panneaux, feu simulé, et spawn du TurtleBot3 Burger Pi Cam (`turtlebot3_burger_pi_cam`). Gazebo Fortress via `ros_gz`, ROS2 Humble.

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
| `x`, `y`, `yaw` | `1.0`, `0.0`, `0.0` | position de départ du robot (le circuit agrandi part en `2.0`, `0.0`, `0.0`) |
| `model` | `turtlebot3_burger_pi_cam` | URDF de `turtlebot3_descriptions` |
| `traffic_light_sim` | `true` | faire changer le feu (`false` : feu fixe au rouge) |
| `caster_friction` | `0.01` | frottement du patin arrière du robot en simulation (`''` : URDF du prof tel quel, voir plus bas) |
| `ground_truth` | `true` | publier `/traffic/detections` depuis Gazebo (`false` quand le vrai détecteur tourne) |
| `software_rendering` | `false` | rendu logiciel (llvmpipe) des capteurs du serveur Gazebo ; à mettre à `true` si le LiDAR renvoie des quarts de scan à `-inf` (vu avec Intel/Mesa dans la distrobox : le robot s'arrête dans le virage SE). Simulation ~25 % plus lente ; la fenêtre garde le GPU |

Topics publiés : `/camera/image_raw` (640 × 480 rgb8, ~30 Hz), `/camera/camera_info`, `/scan`, `/odom`, `/imu`, `/tf`, `/joint_states`, `/clock`, `/traffic_light/state`, `/traffic/detections`, `/gazebo/pose_info`. Commande : `/cmd_vel`.

Faire bouger le robot à la main :

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Circuit

Boucle de 8 × 4,8 m avec une voie centrale et trois intersections en T. Le plan de base (4 × 2,4 m, route de 30 cm) est agrandi par `K = 2` dans `gen_circuit.py` : **route de 60 cm** (plus de trois fois la largeur du Burger, 18 cm), virages de 1 m de rayon. Le couloir est bordé de murs de 25 cm de haut et 2 cm d'épaisseur (cartons du circuit réel), ouverts aux intersections, suivant les virages, fermés au bout de la voie est. Le LiDAR du Burger est à 18,2 cm du sol : il voit les deux murs partout (30 cm de chaque côté au centre du couloir). Les lignes blanches au sol restent en décor. Le robot part en (2.0, 0), cap +x, et tourne dans le sens trigonométrique.

| Intersection | Arrivée | Panneaux |
| --- | --- | --- |
| J1 (4.0, 0) | de l'ouest | stop, avec interdit_gauche juste au-dessus |
| J1 | du nord | interdit_droite |
| J2 (4.0, 4.8) | de l'est | feu (rouge au démarrage, puis alterne rouge / vert), **de l'autre côté de l'intersection**, au coin (x = 3,66) |
| J2 | du sud | interdit_droite |
| J3 (4.0, 2.4) | voie est, fermée par un mur | sens_interdit |

## Panneaux et feu

Les panneaux font 10 cm et le feu 8 × 12,5 cm, centre à 27 cm du sol. Ils sont fixés contre la face intérieure du mur de droite, au-dessus du robot (bas des panneaux à 22 cm, robot haut de 19 cm) et débordent de 10 cm sur le couloir : aucun mur ne les cache à la caméra (13 cm) et le LiDAR passe dessous. Deux panneaux au même endroit sont **superposés**, pas placés l'un devant l'autre : le stop en bas (il doit être vu de près), interdit_gauche 12 cm plus haut. Aucun ne cache l'autre ; le panneau du haut est coupé par le haut de l'image à moins d'environ 70 cm. Un panneau contre le mur n'apparaît dans l'image qu'à plus de 45 cm (la route est large : le panneau est à 25 cm de l'axe). Le sens interdit de J3 est dans l'intersection, côté voie est. Le feu de J2 est **de l'autre côté de l'intersection**, juste après le coin (comme un feu de carrefour vu de face). Le robot s'arrête à 80 cm de lui (`distance_arret_feu` dans `trafficbot_decision/config/decision.yaml`), environ 15 cm avant l'intersection : plus près que 47 cm, le haut du feu sort de l'image. Dans `scripts/gen_circuit.py`, un recul négatif dans `SIGNS` place un panneau après l'intersection. Pas de mât ni de collision. Les sources sont les SVG de `signs/` (`feu_rouge.svg` = rouge allumé, `feu_vert.svg` = vert allumé) ; les mêmes fichiers servent à imprimer les panneaux du circuit réel.

Comme interdit_gauche et interdit_droite ne diffèrent que par la flèche, **pas de retournement horizontal en augmentation de données**.

Le feu simulé (`traffic_light_sim.py`, lancé par défaut) alterne rouge et vert avec une durée tirée entre `<état>_min` et `<état>_max` secondes (6 et 12 par défaut), remplace le modèle dans Gazebo et publie l'état sur `/traffic_light/state` (`std_msgs/String` : `rouge` | `vert`), comme le futur feu connecté. L'état publié ne change qu'une fois le modèle remplacé.

## Suivre la vue du robot : RViz2

RViz2 n'est pas obligatoire : il sert à **voir ce que le robot perçoit**, ce que la fenêtre Gazebo ne montre pas (Gazebo montre le monde, RViz montre les données ROS). La configuration fournie affiche l'image de la caméra (`/camera/image_raw`), le scan du LiDAR (`/scan`, en points orange : on voit ce que le suivi de couloir voit), le modèle du robot et une vue qui le suit.

```bash
ros2 launch trafficbot_gazebo rviz.launch.py          # en plus de la simulation
ros2 launch trafficbot_gazebo rviz.launch.py use_sim_time:=false   # robot réel
```

Sans RViz : `ros2 run rqt_image_view rqt_image_view /camera/image_raw` pour l'image seule, ou dans la fenêtre Gazebo le menu à trois points puis « Image Display » ; pour que la vue Gazebo suive le robot, clic droit sur le robot dans l'arbre des entités puis « Follow ».

## Détecteur vérité terrain

`ground_truth_detector.py` (lancé par défaut) remplace le vrai détecteur en simulation, tant que le modèle de `trafficbot-model` n'est pas prêt. Il n'analyse pas l'image : il lit dans Gazebo la pose exacte du robot et des panneaux (`/gazebo/pose_info`, pont de `/world/circuit/pose/info`), projette chaque panneau dans l'image avec les intrinsèques de `/camera/camera_info`, et publie sur `/traffic/detections` au format du vrai détecteur (voir `docs/BEHAVIOR_TREE.md`) :

- `vision_msgs/Detection2DArray`, une détection par panneau visible, à chaque image de la caméra ;
- classe dans `results[0].hypothesis.class_id` : `stop`, `sens_interdit`, `interdit_gauche`, `interdit_droite`, `feu_rouge`, `feu_vert` ;
- score 1.0, boîte en pixels de l'image d'entrée du détecteur (320 × 320) ;
- `id` = nom du modèle Gazebo, pour le débogage.

La classe vient du nom du modèle (`sign_<classe>_…`, `traffic_light_<J>_<état>`) : un panneau ajouté ou déplacé dans Gazebo est pris en compte sans configuration, et la classe du feu suit le modèle affiché.

| Paramètre | Défaut | Rôle |
| --- | --- | --- |
| `max_distance` | 1.0 m | distance maximale caméra → centre du panneau |
| `max_view_angle_deg` | 75 | panneau ignoré s'il est vu de dos ou trop de biais |
| `min_visible` | 0.5 | part minimale de la boîte dans l'image |
| `max_occlusion` | 0.6 | part maximale cachée par un panneau plus proche |
| `min_box_px` | 4 | taille minimale de la boîte (px de l'image d'entrée) |
| `input_width`, `input_height` | 320 | image d'entrée du détecteur |
| `input_mode` | `stretch` | `stretch` ou `letterbox`, à aligner sur `preprocess.py` de `trafficbot-model` |
| `camera_offset` | `[0.0836, 0, 0.129]` | position de la caméra dans le repère du robot (URDF Pi Cam) |

**Pourquoi 1 m et pas 40 cm.** Les panneaux sont au-dessus du couloir (centre à 27 cm, caméra à 13 cm) : ils sortent par le haut de l'image quand la caméra en est à moins d'environ 35 cm. Avec 40 cm, ils ne seraient publiés que sur quelques centimètres. La décision juge elle-même si un panneau est « proche » (aire de la boîte) et mémorise les interdictions vues de loin, d'où la limite à 1 m.

## Dataset annoté automatiquement

`dataset.launch.py` génère des images de la caméra avec leurs boîtes et leurs labels, sans annotation manuelle (ticket #23) :

```bash
ros2 launch trafficbot_gazebo dataset.launch.py n_images:=2000 out_dir:=~/trafficbot_dataset/sim_v1 seed:=0
```

Le circuit tourne sans fenêtre (`gui:=true` pour la voir), feu simulé actif. Pour chaque image, `scripts/dataset_collector.py` :

1. tire un point de vue : arrivée sur une intersection (0,45 à 1,4 m du bord, décalage latéral ± 6 cm, cap ± 15°) ou position quelconque sur une ligne droite (15 % des images) ; les approches qui montrent les classes les plus rares sont tirées plus souvent ;
2. change l'éclairage toutes les 5 images (intensité 0,35 – 1 et direction du soleil) ;
3. téléporte le robot (`set_pose`) et attend une image rendue après la téléportation ;
4. calcule les boîtes avec la même projection que le détecteur vérité terrain.

Une image est rejetée et retirée si un feu est en train de changer de couleur, ou s'il est coupé au bord de l'image (ses lampes peuvent être hors champ). Vitesse sur la VM : environ 1,5 image/s.

Sortie :

| Fichier | Contenu |
| --- | --- |
| `images/000001.png` | image caméra brute, 640 × 480 |
| `labels/000001.txt` | une ligne par panneau, format YOLO : `classe cx cy w h` normalisés (vide si aucun panneau) |
| `data.yaml` | `nc: 6` et noms des classes, dans l'ordre `stop`, `sens_interdit`, `interdit_gauche`, `interdit_droite`, `feu_rouge`, `feu_vert` |
| `meta.csv` | une ligne par boîte : boîte en px, distance, angle de vue, part visible, part cachée, modèle Gazebo, point de vue, pose du robot, éclairage |
| `previews/` | une image sur 10 avec les boîtes dessinées, pour vérifier à l'œil |

Les coordonnées normalisées ne dépendent pas de la taille de l'image : le passage en 320 × 320 se fait à l'entraînement, avec `preprocess.py` de `trafficbot-model`. `meta.csv` permet de filtrer les petites boîtes (objectif 32 × 32 px à l'entrée du modèle) ou de mesurer le rappel selon la distance.

Règles d'annotation : un panneau est annoté s'il est vu de face (angle < 80°), visible à au moins 20 % dans l'image et caché à au plus 80 % par un panneau plus proche. Un panneau reconnaissable mais non annoté apprendrait au modèle que c'est du fond. Les panneaux vus de dos ou par la tranche ne sont pas annotés.

**Pas de retournement horizontal** en augmentation : `interdit_gauche` et `interdit_droite` ne diffèrent que par la flèche.

## Patin arrière du robot en simulation

L'URDF du prof (`turtlebot3_burger_pi_cam`) ne définit aucun frottement : Gazebo applique μ = 1 partout, y compris au patin arrière fixe (`caster_back_link`), qui frotte alors comme une roue bloquée. Mesuré en boucle ouverte, le robot ne tournait presque pas à gauche en avançant (+1° au lieu de +32° pour v = 0,1 m/s, w = 0,2 rad/s), et normalement à droite. `circuit.launch.py` ajoute au spawn un frottement faible au patin (`caster_friction`, 0,01 par défaut, comme le modèle TurtleBot3 de ROBOTIS) ; le dépôt du prof n'est pas modifié. Après correction : +23° / −26°.

## Modifier le circuit ou les panneaux

Les fichiers `worlds/circuit.sdf`, `params/traffic_lights.yaml`, `params/dataset_views.yaml` et `models/` sont générés : modifier les scripts puis régénérer.

```bash
cd ros2/trafficbot_gazebo
python3 scripts/gen_signs.py     # models/ depuis signs/*.svg (python3-gi, python3-cairo, python3-pil)
python3 scripts/gen_circuit.py   # worlds/circuit.sdf, params/traffic_lights.yaml et params/dataset_views.yaml
```
