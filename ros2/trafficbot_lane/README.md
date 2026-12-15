# trafficbot_lane

Suivi de couloir par LiDAR (`corridor_follower`, ticket #5) et demi-tour (`u_turn_server`, ticket #8, [plus bas](#demi-tour-u_turn_server)). La route est bordée de murs à hauteur du LiDAR (monde Gazebo : `trafficbot_gazebo`, #26 ; circuit réel : cartons).

```bash
ros2 launch trafficbot_lane corridor.launch.py use_sim_time:=true   # avec Gazebo
ros2 launch trafficbot_lane corridor.launch.py                      # robot réel
```

## Topics

| Topic | Type | Sens | Contenu |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | entrée | LiDAR |
| `/cmd_vel` | `geometry_msgs/Twist` | sortie | commande |
| `/traffic/at_intersection` | `std_msgs/Bool` | sortie, à chaque scan | vrai quand une ouverture latérale est vue |
| `/traffic/openings` | `std_msgs/String` | sortie, transient local, à chaque changement | branches ouvertes parmi `gauche`, `tout_droit`, `droite`, séparées par des virgules ; chaîne vide en cul-de-sac (format de #27 et du behavior tree) |

## Principe

Calcul dans `trafficbot_lane/corridor.py`, sans dépendance à ROS (testé par `test/test_corridor.py`). Angles dans le repère du robot : 0 devant, +90° à gauche.

- **Murs latéraux** : droite ajustée sur les points du LiDAR entre 50° et 130° (et symétrique à droite) : distance au mur et angle du mur par rapport au cap. Un ajustement incliné de plus de 30° ou trop dispersé (bord d'ouverture) est rejeté.
- **Ouverture latérale** : médiane des rayons entre 75° et 105° au-delà de 40 cm.
- **Tout droit** : un rayon du cône ±25° va au-delà de 45 cm. Dans un virage, un mur est toujours devant à 30-45 cm, mais des rayons filent le long du couloir : ce n'est pas un cul-de-sac.
- **Cul-de-sac** : ni ouverture latérale, ni tout droit, et les diagonales (25° à 65°) bloquées. Au pied d'un T, les murs latéraux s'arrêtent avant le mur du fond : les diagonales filent dans les branches, et `tout_droit` est publié tant que le robot n'est pas dans l'intersection.
- **Commande** : PID sur *angle des murs + atan(k · erreur latérale)*, l'erreur latérale valant `dL − dR`. S'il ne reste qu'un mur fiable, l'autre est remplacé par un mur virtuel à 30 cm : le robot longe le mur vu (tout droit à une ouverture). La commande n'utilise que les murs fiables du scan en cours ; l'anti-rebond (2 scans) ne concerne que ce qui est publié.
- **Vitesse** : 0,12 m/s, jusqu'à 60 % près d'un mur devant (cône ±10°). Le braquage est borné pour que la roue intérieure garde 2 cm/s vers l'avant.
- **T pris par le pied** (aucun mur latéral, pas de tout droit) : avancer au centre de l'intersection, puis tourner sur place du côté `preferred_turn` (droite par défaut) jusqu'à retrouver un mur aligné. Le choix de branche commandé par la décision est l'objet de #10.
- **Cul-de-sac** : approche lente jusqu'à 22 cm du fond (mesurés au LiDAR) puis arrêt. Le demi-tour est fait par `u_turn_server` (ci-dessous).

Paramètres : `config/corridor.yaml`.

## Validation dans Gazebo

Monde `trafficbot_gazebo` avec murs, robot seul piloté par `corridor_follower` :

| Essai | Résultat |
| --- | --- |
| Tour complet depuis (1,0 ; 0) | 360° en 167 s, écart max à l'axe de la route 1,1 cm (contact au-delà de 6,1 cm) |
| J1 et J2 sur le tour | `at_intersection` vrai, `openings = gauche,tout_droit` |
| Voie du milieu vers le sud : J3 | `gauche,tout_droit`, le robot continue tout droit |
| Puis J1 par le pied du T | `gauche,droite`, rotation au centre, départ vers l'ouest, écart max 0,8 cm |
| Cul-de-sac de la voie est | `openings = ""`, arrêt à 22 cm du fond |

Tests unitaires (scans synthétiques par lancer de rayons) :

```bash
cd ros2/trafficbot_lane && python3 -m pytest test/
```

## Demi-tour (`u_turn_server`)

Serveur de l'action `/u_turn` (`trafficbot_interfaces/action/UTurn`), appelé par le behavior tree en `DEMI_TOUR` (cul-de-sac, ou intersection sans branche autorisée).

```bash
ros2 launch trafficbot_lane u_turn.launch.py                     # robot réel, derrière le mux
ros2 launch trafficbot_lane u_turn.launch.py cmd_vel:=/cmd_vel   # seul, sans le mux
ros2 action send_goal /u_turn trafficbot_interfaces/action/UTurn "{angle: 3.14159}" --feedback
```

| Topic / action | Type | Sens | Contenu |
| --- | --- | --- | --- |
| `/u_turn` | `trafficbot_interfaces/action/UTurn` | action | but `angle` (rad, π par défaut, négatif : sens horaire) ; retour `angle_restant` ; résultat `success`, `message` (bilan) |
| `/odom` | `nav_msgs/Odometry` | entrée | angle tourné |
| `/scan` | `sensor_msgs/LaserScan` | entrée | murs (alignement, recentrage, recul) |
| `/cmd_vel` | `geometry_msgs/Twist` | sortie, 20 Hz pendant la manœuvre seulement | remappé sur `/cmd_vel/u_turn` par défaut : le mux le recopie en `DEMI_TOUR` |

Un seul demi-tour à la fois (un deuxième but est refusé) ; le but est annulable (le robot s'arrête).

### Principe

Calcul dans `trafficbot_lane/u_turn.py`, sans ROS (testé par `test/test_u_turn.py`).

Le couloir fait 30 cm. En pivotant sur place, le Burger balaie un disque de 12,4 cm de rayon autour du milieu de l'essieu (coin arrière de la boîte de collision de l'URDF, décalée de 3,2 cm vers l'arrière) : il tient dans le couloir s'il est à moins de 2,6 cm du centre. La manœuvre enchaîne :

1. **Dégagement** : si le mur du fond entre dans ce disque, recul en ligne droite (10 cm au plus). Le suivi de couloir s'arrête à 22 cm du fond (19 cm de l'essieu) et la décision déclenche le demi-tour dès 35 cm : en pratique il n'y a pas de recul.
2. **Rotation** de l'angle demandé, mesurée à l'odométrie, avec une rampe au départ et un ralentissement à la fin (0,25 rad/s minimum, sinon le patin arrière accroche). Le centre de rotation est placé sur l'axe du couloir (`v = ω · décalage`, mesuré au LiDAR) : un robot décentré balaie moins près du mur.
3. **Alignement** : l'odométrie dérive quand les roues patinent. Le robot s'arrête, attend deux scans pris à l'arrêt, mesure l'angle des murs latéraux (même ajustement de droite que le suivi de couloir) et corrige son cap, jusqu'à être à moins de 3° (4 essais au plus ; une correction de plus de 25° n'est pas crue).
4. **Recentrage** : si les distances gauche et droite diffèrent de plus de 4 cm (décalage > 2 cm), le robot avance doucement en se recentrant (commande du suivi de couloir, 20 cm au plus), puis se réaligne.

Sans mur latéral (monde vide), l'alignement et le recentrage sont sautés : seule l'odométrie compte. Au bout de 25 s, la manœuvre échoue (`success: false`) et le robot s'arrête.

Paramètres : `config/u_turn.yaml` (l'analyse des murs reprend les noms de `corridor.yaml`).

### Tester le demi-tour seul

Dans Gazebo, couloir fermé de 1,2 m (`trafficbot_gazebo/worlds/couloir_ferme.sdf`), robot à 20 cm du mur du fond, serveur branché directement sur `/cmd_vel` :

```bash
ros2 launch trafficbot_gazebo demi_tour.launch.py                  # y:=0.015 yaw:=0.1 pour un départ décalé
ros2 run trafficbot_lane u_turn_check                              # autre terminal
```

`u_turn_check` envoie le but, puis vérifie l'angle tourné (odométrie, ±10°), l'alignement sur les murs (< 3°) et le centrage (< 2 cm) ; il affiche `DEMI-TOUR OK` ou `DEMI-TOUR EN ÉCHEC` (code de sortie 0 ou 1). Il marche aussi sur le robot réel, posé dans un cul-de-sac en carton, avec `u_turn.launch.py cmd_vel:=/cmd_vel`.

Avec tout le reste (behavior tree et mux) : `ros2 launch trafficbot_decision simulation.launch.py x:=2.6 y:=1.2 yaw:=0` pose le robot dans la voie est, qui finit en cul-de-sac.

Tests unitaires : un simulateur cinématique fait pivoter la silhouette du Burger (boîte de collision et roues de l'URDF) dans un couloir fermé de 30 cm, avec un LiDAR à 5 Hz par lancer de rayons. Départs centré, décalé de 2 cm, de travers de 6°, trop près du fond, odométrie faussée de 8 %, sens horaire, monde vide, annulation et délai dépassé : le robot finit dans l'autre sens à moins de 3°, à moins de 2 cm du centre, sans que la silhouette touche un mur (jeu minimal 1,4 cm).

## À savoir

- **Patin arrière du Burger en simulation** : l'URDF du prof ne définit aucun frottement ; le patin arrière fixe frottait comme une roue bloquée et le robot ne tournait presque pas à gauche en avançant. `circuit.launch.py` lui donne un frottement faible au spawn (`caster_friction:=0.01`, URDF du prof inchangé).
- La réponse en rotation du robot simulé vaut environ la moitié de la commande : les gains en tiennent compte. Ils seront à réajuster sur le robot réel (#13).
