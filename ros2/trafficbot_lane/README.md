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
- **Cul-de-sac** : approche lente jusqu'à 22 cm du fond (mesurés au LiDAR) puis arrêt. Le demi-tour est l'objet de #8.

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
