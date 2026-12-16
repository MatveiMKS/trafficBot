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
| `/traffic/branch_choice` | `std_msgs/String` | entrée, transient local | `gauche`, `tout_droit` ou `droite`, publié par la décision à l'entrée d'une intersection (#10) |
| `/odom` | `nav_msgs/Odometry` | entrée | cap du robot, pour mesurer la rotation vers une branche |
| `/cmd_vel` | `geometry_msgs/Twist` | sortie | commande |
| `/traffic/at_intersection` | `std_msgs/Bool` | sortie, à chaque scan | vrai quand une ouverture latérale est vue **et que les ouvertures sont stables** (`settle_scans`, environ 0,6 s) |
| `/traffic/openings` | `std_msgs/String` | sortie, transient local, à chaque changement | branches ouvertes parmi `gauche`, `tout_droit`, `droite`, séparées par des virgules ; chaîne vide en cul-de-sac (format de #27 et du behavior tree) |

## Principe

Calcul dans `trafficbot_lane/corridor.py`, sans dépendance à ROS (testé par `test/test_corridor.py`). Angles dans le repère du robot : 0 devant, +90° à gauche.

- **Dimensions** : tous les seuils sont réglés pour un couloir de **60 cm** (`corridor_width`, `side_open_dist` 80 cm, `front_open_dist` 90 cm…), celui du circuit agrandi de `trafficbot_gazebo`. Pour un autre couloir, adapter ces seuils (`config/corridor.yaml`).
- **Murs latéraux** : droite ajustée sur les points du LiDAR entre 50° et 130° (et symétrique à droite) : distance au mur et angle du mur par rapport au cap. Un ajustement incliné de plus de 30° ou trop dispersé (bord d'ouverture) est rejeté.
- **Ouverture latérale** : médiane des rayons entre 75° et 105° au-delà de 40 cm.
- **Tout droit** : un rayon du cône ±25° va au-delà de 45 cm. Dans un virage, un mur est toujours devant à 30-45 cm, mais des rayons filent le long du couloir : ce n'est pas un cul-de-sac.
- **Cul-de-sac** : ni ouverture latérale, ni tout droit, et les diagonales (25° à 65°) bloquées. Au pied d'un T, les murs latéraux s'arrêtent avant le mur du fond : les diagonales filent dans les branches, et `tout_droit` est publié tant que le robot n'est pas dans l'intersection.
- **Commande** : PID sur *angle des murs + atan(k · erreur latérale)*, l'erreur latérale valant `dL − dR`. S'il ne reste qu'un mur fiable, l'autre est remplacé par un mur virtuel à 30 cm : le robot longe le mur vu (tout droit à une ouverture). La commande n'utilise que les murs fiables du scan en cours ; l'anti-rebond (2 scans) ne concerne que ce qui est publié.
- **Vitesse** : 0,12 m/s, jusqu'à 60 % près d'un mur devant (cône ±10°). Le braquage est borné pour que la roue intérieure garde 2 cm/s vers l'avant.
- **Choix de branche (#10)** : quand la décision publie `gauche` ou `droite` à une intersection, le robot continue en longeant le mur qui reste, jusqu'à être **en face de l'ouverture choisie** : le centre de l'ouverture, vu par le LiDAR (rayons de 35° à 150°), atteint ±85° (environ 7 cm avant le centre de l'intersection). Il pivote alors sur place de 90° (mesurés avec `/odom`, arrêt 6° avant), puis le suivi de couloir reprend dans la branche. `tout_droit` : il longe le mur qui continue (carrefour sans mur : tout droit). Un choix sur une ouverture qui n'existe pas est ignoré. Le choix est oublié en sortie d'intersection. Pendant et après la rotation, `at_intersection` reste vrai jusqu'à la vraie sortie de l'intersection (`exit_scans`, 4 scans sans ouverture, et au moins `exit_distance`, 30 cm, parcourus depuis la rotation : en se recentrant, le robot perd l'ouverture de vue alors qu'il est encore dans le carrefour) et `openings` ne change plus : au milieu du carrefour, les ouvertures battent, et la décision y verrait une nouvelle intersection, republierait le choix, et le robot pivoterait une seconde fois. La vitesse est limitée à 0,10 m/s dans une intersection, pour laisser le temps de la rotation.
- **T pris par le pied** (aucun mur latéral, pas de tout droit), sans choix reçu : avancer au centre de l'intersection, puis tourner sur place du côté `preferred_turn` (droite par défaut). Avec un choix, c'est la rotation ci-dessus.
- **Cul-de-sac** : approche lente jusqu'à 22 cm du fond (mesurés au LiDAR) puis arrêt. Le demi-tour est fait par `u_turn_server` ([plus bas](#demi-tour-u_turn_server)).
- **Secteur aveugle du LiDAR simulé** : le `gpu_lidar` de Gazebo calcule le scan avec quatre caméras de 90°. Sur certaines cartes graphiques (Intel/Mesa dans la distrobox), quand un mur frôle le bord du champ d'une caméra, tout son quart du scan vaut `-inf` (« plus près que 12 cm ») alors que rien n'est si proche : à l'entrée du virage SE, le robot se croyait en cul-de-sac et s'arrêtait. Un vrai LDS-01 ne produit jamais ça : au moins `inf_block_min` (80) rayons `-inf` consécutifs sont ignorés (le bug efface des quarts entiers de 90 rayons) ; un bloc plus court, comme un vrai mur à moins de 12 cm (~55 rayons au plus sans contact), reste un obstacle proche. Un secteur aveugle n'est ni un mur ni une ouverture. Sans rayon valide devant, ni cul-de-sac ni arrêt : le robot suit les murs latéraux à `blind_speed_ratio` (50 %) de la vitesse. Test : `test/data/scan_virage_se_aveugle.txt`, scan réel enregistré dans Gazebo.

**Suspendu pendant un demi-tour.** Quand `/decision/state` vaut `DEMI_TOUR`, `u_turn_server` fait pivoter le robot et les murs vus de travers ressemblent à une intersection. Le suivi publie alors `at_intersection` et `junction_ahead` à faux et une vitesse nulle, puis repart d'un état neuf à la fin de la manœuvre.

**Ouvertures stables.** En entrant dans un T par le pied, une seule ouverture est vue d'abord, l'autre environ 0,5 s plus tard. Publier tout de suite ferait décider la décision sur des ouvertures incomplètes : avec `droite` interdite et seule `droite` vue, aucune branche n'est autorisée et le robot fait demi-tour à tort. `at_intersection` passe donc à vrai, et `openings` est publié, seulement quand les ouvertures sont inchangées depuis `settle_scans` scans. Hors intersection (cul-de-sac, virage), `openings` est publié tout de suite.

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

La route fait 60 cm. En pivotant sur place, le Burger balaie un disque de 12,4 cm de rayon autour du milieu de l'essieu (coin arrière de la boîte de collision de l'URDF, décalée de 3,2 cm vers l'arrière) : il tient dans la route s'il est à moins de 17 cm du centre. La manœuvre enchaîne :

1. **Dégagement** : si le mur du fond entre dans ce disque, recul en ligne droite (10 cm au plus). Le suivi de couloir s'arrête à 22 cm du fond (19 cm de l'essieu) et la décision déclenche le demi-tour dès 35 cm : en pratique il n'y a pas de recul.
2. **Rotation** de l'angle demandé, mesurée à l'odométrie, avec une rampe au départ et un ralentissement à la fin (0,25 rad/s minimum, sinon le patin arrière accroche). Le centre de rotation est placé sur l'axe du couloir (`v = ω · décalage`, mesuré au LiDAR) : un robot décentré balaie moins près du mur.
3. **Alignement** : l'odométrie dérive quand les roues patinent. Le robot s'arrête, attend deux scans pris à l'arrêt, mesure l'angle des murs latéraux (même ajustement de droite que le suivi de couloir, sur un secteur de ±25° autour de ±90° au lieu de ±40° : près du fond, les rayons à 130° touchent déjà le mur du fond) et corrige son cap, jusqu'à être à moins de 3° (4 essais au plus ; une correction de plus de 25° n'est pas crue).
4. **Recentrage** : si les distances gauche et droite diffèrent de plus de 4 cm (décalage > 2 cm), le robot avance doucement en se recentrant (commande du suivi de couloir, 20 cm au plus ; s'il ne voit plus qu'un mur, il le longe), puis se réaligne.

Sans mur latéral (monde vide), l'alignement et le recentrage sont sautés : seule l'odométrie compte. Au bout de 25 s, la manœuvre échoue (`success: false`) et le robot s'arrête.

Paramètres : `config/u_turn.yaml` (l'analyse des murs reprend les noms de `corridor.yaml`).

### Tester le demi-tour seul

Dans Gazebo, couloir fermé de 2,4 m et 60 cm de large (`trafficbot_gazebo/worlds/couloir_ferme.sdf`), robot à 20 cm du mur du fond, serveur branché directement sur `/cmd_vel` :

```bash
ros2 launch trafficbot_gazebo demi_tour.launch.py                  # y:=0.05 yaw:=0.1 pour un départ décalé
ros2 run trafficbot_lane u_turn_check                              # autre terminal
```

`u_turn_check` envoie le but, puis vérifie l'angle tourné (odométrie, ±10°), l'alignement sur les murs (< 3°) et le centrage (< 2 cm) ; il affiche `DEMI-TOUR OK` ou `DEMI-TOUR EN ÉCHEC` (code de sortie 0 ou 1). Il marche aussi sur le robot réel, posé dans un cul-de-sac en carton, avec `u_turn.launch.py cmd_vel:=/cmd_vel`.

Avec tout le reste (behavior tree et mux) : `ros2 launch trafficbot_decision simulation.launch.py x:=5.2 y:=2.4 yaw:=0` pose le robot dans la voie est, qui finit en cul-de-sac.

Tests unitaires : un simulateur cinématique fait pivoter la silhouette du Burger (boîte de collision et roues de l'URDF) dans un couloir fermé de 60 cm, avec un LiDAR à 5 Hz par lancer de rayons. Départs centré, décalé de 1 à 10 cm, de travers de 6°, trop près du fond, odométrie faussée de 8 %, sens horaire, monde vide, annulation et délai dépassé : le robot finit dans l'autre sens à moins de 3°, à moins de 2 cm du centre, sans que la silhouette touche un mur.

## À savoir

- **Patin arrière du Burger en simulation** : l'URDF du prof ne définit aucun frottement ; le patin arrière fixe frottait comme une roue bloquée et le robot ne tournait presque pas à gauche en avançant. `circuit.launch.py` lui donne un frottement faible au spawn (`caster_friction:=0.01`, URDF du prof inchangé).
- La réponse en rotation du robot simulé vaut environ la moitié de la commande : les gains en tiennent compte. Ils seront à réajuster sur le robot réel (#13).
