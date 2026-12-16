# trafficbot_lane

Suivi de couloir par LiDAR (`corridor_follower`, ticket #5). La route est bordée de murs à hauteur du LiDAR (monde Gazebo : `trafficbot_gazebo`, #26 ; circuit réel : cartons).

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
- **Cul-de-sac** : approche lente jusqu'à 22 cm du fond (mesurés au LiDAR) puis arrêt. Le demi-tour est l'objet de #8.
- **Secteur aveugle du LiDAR simulé** : le `gpu_lidar` de Gazebo calcule le scan avec quatre caméras de 90°. Sur certaines cartes graphiques (Intel/Mesa dans la distrobox), quand un mur frôle le bord du champ d'une caméra, tout son quart du scan vaut `-inf` (« plus près que 12 cm ») alors que rien n'est si proche : à l'entrée du virage SE, le robot se croyait en cul-de-sac et s'arrêtait. Un vrai LDS-01 ne produit jamais ça : au moins `inf_block_min` (80) rayons `-inf` consécutifs sont ignorés (le bug efface des quarts entiers de 90 rayons) ; un bloc plus court, comme un vrai mur à moins de 12 cm (~55 rayons au plus sans contact), reste un obstacle proche. Un secteur aveugle n'est ni un mur ni une ouverture. Sans rayon valide devant, ni cul-de-sac ni arrêt : le robot suit les murs latéraux à `blind_speed_ratio` (50 %) de la vitesse. Test : `test/data/scan_virage_se_aveugle.txt`, scan réel enregistré dans Gazebo.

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

## À savoir

- **Patin arrière du Burger en simulation** : l'URDF du prof ne définit aucun frottement ; le patin arrière fixe frottait comme une roue bloquée et le robot ne tournait presque pas à gauche en avançant. `circuit.launch.py` lui donne un frottement faible au spawn (`caster_friction:=0.01`, URDF du prof inchangé).
- La réponse en rotation du robot simulé vaut environ la moitié de la commande : les gains en tiennent compte. Ils seront à réajuster sur le robot réel (#13).
