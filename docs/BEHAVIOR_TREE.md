# Behavior tree de décision

Le paquet `trafficbot_decision` décide à chaque instant ce que le robot doit faire face au code de la route. Il lit les détections de panneaux, l'état du feu connecté, le LiDAR et les signaux du suivi de couloir (intersection, ouvertures), puis publie l'action en cours, la branche à prendre et les branches interdites.

La décision est un **behavior tree** (bibliothèque [py_trees](https://py-trees.readthedocs.io/)). Elle remplace la machine à états de la première version : les entrées, les sorties et les règles du code de la route sont les mêmes, seule la structure de décision change.

Ce document est le contrat entre la décision et les autres paquets. Les noms de topics marqués *proposé* restent à valider en groupe.

## Vue d'ensemble

```mermaid
flowchart LR
    cam[Caméra<br>/camera/image_raw] --> det[trafficbot_detection]
    det -- /traffic/detections --> bt[trafficbot_decision]
    feu[Feu connecté] -- /traffic_light/state --> bt
    lidar[LiDAR] -- /scan --> bt
    lane[suivi de couloir] -- /traffic/at_intersection<br>/traffic/junction_ahead<br>/traffic/openings --> bt
    bt -- /decision/state --> lane
    bt -- /traffic/branch_choice --> lane
    bt -- /traffic/forbidden_branches --> lane
    bt -- action /u_turn --> ut[serveur de demi-tour]
    bt -- /decision/state --> mux[cmd_vel_mux]
    lane -- /cmd_vel/corridor --> mux
    ut -- /cmd_vel/u_turn --> mux
    mux -- /cmd_vel --> robot[Robot]
```

La décision ne publie pas sur `/cmd_vel`. Le nœud `cmd_vel_mux` est le seul à le faire : selon `/decision/state`, il recopie la commande du suivi de couloir ou du demi-tour, ou arrête le robot (voir [Arbitrage de /cmd_vel](#arbitrage-de-cmd_vel)).

Le circuit est délimité par des murs latéraux (cartons en réel) à hauteur du LiDAR. Le suivi de couloir publie les ouvertures qu'il voit sur `/traffic/openings`.

## L'arbre

```mermaid
flowchart TD
    root{{"? Décision<br>(Selector sans mémoire)"}}
    root --> s1["→ Cul-de-sac"]
    root --> s7["→ Robot trop proche"]
    root --> s2["→ Feu bloquant"]
    root --> s3["→ Stop à respecter"]
    root --> s8["→ Intersection occupée"]
    root --> s4["→ Intersection"]
    root --> a5(["Suivre"])
    s1 --> c1(["Cul-de-sac ou face à face ?"]) & a1(["DemiTour"])
    s7 --> c7(["Robot trop proche ?"]) & a7(["GarderDistance"])
    s8 --> c8(["Intersection occupée ?"]) & a8(["CederPassage"])
    s2 --> c2(["Feu bloquant ?"]) & a2(["AttendreVert"])
    s3 --> c3(["Stop à respecter ?"]) & a3(["Arrêt 3 s"])
    s4 --> c4(["À l'intersection ?"]) & sel{{"? Branche ou impasse"}}
    sel --> s5["→ Branche autorisée"] & a6(["DemanderDemiTour"])
    s5 --> c5(["Branche autorisée ?"]) & a4(["ChoisirBranche"])
```

`?` est un **Selector** : il essaie ses enfants dans l'ordre et s'arrête au premier qui réussit ou tourne encore. `→` est une **Sequence** : la condition, puis l'action. Les deux sont sans mémoire : tout l'arbre est ré-évalué à chaque tick (20 Hz).

Conséquences :

- **Les priorités sont l'ordre des enfants** : cul-de-sac > robot trop proche > feu > stop > intersection occupée > intersection > suivre. Les branches « robot trop proche » et « intersection occupée » ne servent qu'à plusieurs robots (voir [Plusieurs robots](#plusieurs-robots)) : avec un seul robot, leurs topics sont muets et elles ne se déclenchent jamais.
- **La préemption est automatique** : si une branche plus prioritaire devient vraie, l'action en cours est interrompue (py_trees appelle son `terminate`). Un mur qui apparaît pendant l'attente au feu, ou un stop au milieu d'une intersection, n'ont pas besoin d'une transition dédiée.
- **Une action commencée va au bout** : chaque condition vaut « la situation est vraie, *ou* l'action que je protège est déjà en cours ». L'arrêt au stop dure 3 s même si le panneau sort de l'image, le demi-tour continue même si le mur sort du cône LiDAR.

### Actions

Le nom de l'action active est publié sur `/decision/state`.

| Action (`/decision/state`) | Ce que fait le robot | Se termine quand | Qui commande `/cmd_vel` |
| --- | --- | --- | --- |
| `SUIVRE` | suit le couloir | jamais (action par défaut) | suivi de couloir |
| `ARRET_STOP` | arrêté au panneau stop | `duree_stop` écoulée | personne (vitesse nulle) |
| `ATTENTE_FEU` | arrêté au feu rouge ou orange | `/traffic_light/state` vaut `vert` (ou `feu_vert` vu si le topic est muet) | personne (vitesse nulle) |
| `CHOIX_BRANCHE` | traverse l'intersection par la branche publiée | `/traffic/at_intersection` repasse à `false` | suivi de couloir, branche imposée |
| `DEMI_TOUR` | pivote de 180° | l'action `/u_turn` a répondu | serveur de l'action `/u_turn` |

Quand une action se termine, l'arbre est tiqué une seconde fois dans le même cycle, pour que l'action suivante démarre tout de suite.

### Conditions

| Condition | Vraie quand |
| --- | --- |
| Cul-de-sac ? | mur devant (distance LiDAR minimale dans un cône de ±20° < `distance_mur`) **et** aucune ouverture sur `/traffic/openings` ; ou une impasse a demandé un demi-tour ; ou le demi-tour est en cours |
| Feu bloquant ? | un feu armé et le robot à son point d'arrêt (voir [Où s'arrêter](#où-sarrêter-au-stop-et-au-feu)), et le topic du feu vaut `rouge` ou `orange` ; ou l'attente est en cours |
| Stop à respecter ? | un `stop` armé, le robot à son point d'arrêt, hors délai de grâce et pas déjà respecté ; ou l'arrêt est en cours |
| À l'intersection ? | `/traffic/at_intersection` vaut `true` |
| Branche autorisée ? | il reste une branche ouverte et non interdite ; ou la traversée est en cours |

Si on arrive à une intersection sans branche autorisée, `DemanderDemiTour` lève un drapeau et réussit : au tick suivant, la branche Cul-de-sac prend la main.

### Mur devant et cul-de-sac

Avec les murs latéraux, un mur devant est normal dans un virage. Le demi-tour n'est déclenché que si **aucune ouverture** n'est publiée. Tant que `/traffic/openings` n'a jamais rien publié (suivi de couloir pas encore prêt), un mur devant suffit, comme dans la première version.

### Blackboard

Les nœuds de l'arbre partagent un objet `Contexte` (`contexte.py`), qui joue le rôle de blackboard : le nœud ROS y écrit les dernières entrées, les conditions y lisent, les actions y écrivent leurs décisions. Il ne dépend ni de ROS ni de py_trees.

## Filtrage des détections

Une détection seule ne déclenche rien. Une classe est prise en compte si :

- son score est au moins `score_min` (0,5) ;
- elle apparaît sur `images_confirmation` (3) messages consécutifs.

Pour le stop et le feu, la détection ne dit pas *où* s'arrêter : voir ci-dessous.

Les interdictions sont mémorisées dès qu'elles sont confirmées, même de loin, car on les voit avant d'arriver à l'intersection.

### Où s'arrêter au stop et au feu

La caméra **arme** l'arrêt, le LiDAR dit **où** :

1. Un `stop` ou un feu confirmé à moins de `distance_armement` (1 m) arme l'arrêt. La distance vient de la hauteur de la boîte (modèle sténopé : `distance = focale_y × hauteur réelle / hauteur de la boîte`, avec `focale_y` = focale verticale / hauteur de l'image, lue sur `/camera/camera_info`). Une boîte qui touche le haut de l'image (panneau coupé) n'est pas utilisée pour la distance.
2. Le robot s'arrête à l'**entrée de l'intersection** vue par le LiDAR : `/traffic/junction_ahead` (le secteur diagonal 45-65° d'un côté file loin, environ 10 cm avant l'ouverture latérale) ou, à défaut, `/traffic/at_intersection`. À J1 (venant de l'ouest), le robot s'arrête au niveau du panneau.
3. Si aucune intersection n'apparaît, arrêt de secours après avoir parcouru la distance estimée du panneau + `marge_sans_jonction` (0,15 m), mesurée sur `/odom`.

Avec un détecteur qui ne donne pas la hauteur de la boîte (hauteur nulle), on retombe sur l'ancienne règle : arrêt dès que l'aire de la boîte atteint `aire_min` (2 %).

Pourquoi pas la taille de la boîte seule : elle dépend de l'éclairage, du biais de vue et du modèle de détection, et le panneau sort du champ de la caméra vers 30 cm. La géométrie du circuit (l'intersection) est la même en simulation et sur le circuit réel.

**Feu : arrêt à distance.** Le feu est de l'autre côté de l'intersection, au-dessus du robot. À l'entrée de l'intersection, il serait à ~30 cm de la caméra et son haut sortirait de l'image : le robot ne verrait plus le vert. Pour le feu, le robot s'arrête donc quand il est à `distance_arret_feu` (0,50 m) du feu : la position du feu est notée sur l'odométrie (position + distance estimée) à chaque vue où la boîte n'est pas coupée, et le robot s'arrête quand l'odométrie l'amène à 0,50 m. L'entrée de l'intersection (`junction_ahead`, `at_intersection`) reste un garde-fou : le robot n'entre jamais au rouge. Le stop, lui, garde l'arrêt à l'entrée de l'intersection.

Le feu est désarmé quand le robot s'engage dans l'intersection, ou quand l'attente se termine au vert : un passage au rouge pendant la traversée n'arrête pas le robot au milieu.

### Délai de grâce du stop

Quand le robot repart d'un stop, le panneau est souvent encore dans l'image. Un stop respecté reste ignoré tant qu'il est visible : un nouvel arrêt ne peut venir qu'après `oubli_stop` (1 s) sans voir de stop. En plus, pendant `delai_grace_stop` (5 s) après la fin de l'arrêt, les stops sont ignorés.

### Le feu

Le topic `/traffic_light/state` fait foi pour la couleur : la vision confond facilement rouge et vert. La vision sert à savoir qu'un feu est là (arrêt armé) ; le point d'arrêt est l'entrée de l'intersection (voir plus haut). Si le topic n'a rien publié depuis `timeout_feu` (2 s), il est considéré comme muet et on se rabat sur la classe vue : `feu_rouge` pour s'arrêter, `feu_vert` pour repartir. Un nœud du feu planté au rouge ne bloque donc pas le robot. L'orange est traité comme le rouge.

**Caméra seule** (`source_feu: vision`, mis par `simulation.launch.py detector:=onnx`) : le topic du feu est ignoré, la couleur vient uniquement du détecteur. Le robot s'arrête sur un `feu_rouge` confirmé (3 images) au point d'arrêt, et ne repart qu'après `images_confirmation_vert` (5) images consécutives de `feu_vert` : une confusion rouge/vert isolée ne le lance pas dans l'intersection. Si le feu sort de l'image pendant l'attente, le robot reste arrêté (pas de délai qui le ferait repartir). Le feu de J2 est de l'autre côté de l'intersection et le robot s'arrête à 0,50 m de lui : il reste visible, en entier, pendant l'attente.

## Branches

| Panneau | Branche interdite |
| --- | --- |
| `interdit_gauche` | `gauche` |
| `interdit_droite` | `droite` |
| `sens_interdit` | la branche où il est posé, déduite de sa position dans l'image : tiers gauche → `gauche`, tiers central → `tout_droit`, tiers droit → `droite` |

Hypothèse à valider : le panneau `sens_interdit` est posé à l'entrée de la branche qu'il interdit, visible depuis l'approche de l'intersection.

En entrant dans `CHOIX_BRANCHE`, l'arbre prend la première branche de `preference_branches` (`tout_droit`, `droite`, `gauche` par défaut) qui est **ouverte** (d'après `/traffic/openings`, toutes si rien n'est publié) et **non interdite**, puis la publie. S'il n'y en a aucune, il fait demi-tour.

Les interdictions sont oubliées à la sortie de l'intersection et après un demi-tour. Si un stop ou un feu interrompt la traversée, elles sont gardées pour la reprise.

## Interfaces

### Entrées

| Topic | Type | Produit par | Usage |
| --- | --- | --- | --- |
| `/traffic/detections` | `vision_msgs/Detection2DArray` | `trafficbot_detection` | panneaux et feux ; classe dans `results[i].hypothesis.class_id`, boîte en pixels de l'image d'entrée du détecteur (320×320) |
| `/traffic_light/state` | `std_msgs/String` | feu connecté | `rouge`, `orange`, `vert` |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR | mur devant le robot |
| `/traffic/at_intersection` (*proposé*) | `std_msgs/Bool` | suivi de couloir | `true` quand le robot entre dans l'intersection, `false` quand il en sort |
| `/traffic/openings` (*proposé*) | `std_msgs/String` | suivi de couloir (#5) | ouvertures vues, séparées par des virgules (`gauche,tout_droit`), chaîne vide si aucune |
| `/traffic/junction_ahead` | `std_msgs/Bool` | suivi de couloir | `true` juste avant l'entrée d'une intersection : point d'arrêt du stop et du feu |
| `/odom` | `nav_msgs/Odometry` | robot | distance parcourue (arrêt de secours sans intersection) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | caméra | focale, pour la distance des panneaux |

### Sorties

| Topic | Type | QoS | Contenu |
| --- | --- | --- | --- |
| `/decision/state` (*proposé*) | `std_msgs/String` | transient local | nom de l'action active, republié à chaque tick (20 Hz) : sert aussi de signal de vie au mux |
| `/traffic/branch_choice` (*proposé*) | `std_msgs/String` | transient local | `gauche`, `tout_droit` ou `droite`, publié en entrant dans `CHOIX_BRANCHE` |
| `/traffic/forbidden_branches` (*proposé*) | `std_msgs/String` | transient local | branches interdites séparées par des virgules (`droite,tout_droit`), vide si aucune |
| `/decision/tree` | `std_msgs/String` | transient local | dessin de l'arbre avec l'état de chaque nœud, publié à chaque changement (débogage, à afficher dans Foxglove) |

`/traffic/branch_choice` ne contient jamais une branche interdite.

### Action de demi-tour

Action `/u_turn`, type `trafficbot_interfaces/action/UTurn` :

```
float32 angle 3.14159   # but : angle à tourner (rad)
---
bool success            # résultat
string message
---
float32 angle_restant   # retour pendant la manœuvre
```

L'arbre envoie le but en entrant dans `DEMI_TOUR` et passe à la suite quand le résultat arrive. Le serveur est `u_turn_server` (`trafficbot_lane`, #8, voir [son README](../ros2/trafficbot_lane/README.md#demi-tour-u_turn_server)) : rotation à l'odométrie, puis alignement et recentrage au LiDAR. Si le serveur n'est pas lancé, l'arbre simule une manœuvre de `duree_demi_tour_simule` secondes.

## Arbitrage de /cmd_vel

Le nœud `cmd_vel_mux` (`trafficbot_decision`) est le **seul** publieur de `/cmd_vel`. Les nœuds qui conduisent publient sur leur propre topic (remappé dans le launch) et le mux choisit, à 20 Hz, laquelle des commandes passe :

| `/decision/state` | Commande publiée sur `/cmd_vel` |
| --- | --- |
| `SUIVRE` | celle de `/cmd_vel/corridor` (suivi de couloir, #5) |
| `CHOIX_BRANCHE` | celle de `/cmd_vel/corridor` (le suivi longe la branche choisie, #10) |
| `ARRET_STOP`, `ATTENTE_FEU` | vitesse nulle |
| `DISTANCE_SECURITE`, `CEDER_PASSAGE` | vitesse nulle (autre robot devant, intersection occupée) |
| `DEMI_TOUR` | celle de `/cmd_vel/u_turn` (serveur `/u_turn`, #8) |
| autre | vitesse nulle (état inconnu) |

Quand l'action change, le mux publie aussitôt, sans attendre le cycle suivant : l'arrêt au stop est immédiat.

### Sécurité

- **Décision muette** : vitesse nulle si `/decision/state` n'a rien publié depuis `timeout_etat` (0,5 s). Le behavior tree republie l'état à chaque tick, ce silence veut donc dire que la décision est plantée.
- **Source muette** : vitesse nulle si la source active n'a rien publié depuis `timeout_source` (0,5 s).
- **Commandes périmées** : quand la source change (par exemple `ARRET_STOP` → `SUIVRE`), les commandes reçues avant sont ignorées ; le robot repart au premier message frais. `SUIVRE` ↔ `CHOIX_BRANCHE` garde la même source, sans coupure.
- Vitesse nulle au démarrage, avant le premier état, et à l'arrêt du nœud.

### Demi-tour simulé

Si personne ne publie sur `/cmd_vel/u_turn` (serveur #8 pas lancé, `demi_tour:=false` dans `simulation.launch.py`), le behavior tree simule un demi-tour de `duree_demi_tour_simule` (3 s) et le mux fait pivoter le robot sur place à `vitesse_demi_tour_simule` (π/3 rad/s), soit 180° en 3 s. Dès que le serveur publie, le mux recopie sa commande. `demi_tour_simule: false` coupe ce mode.

### Topics du mux

| Topic | Sens | Type | QoS |
| --- | --- | --- | --- |
| `/decision/state` | entrée | `std_msgs/String` | transient local, depth 1 |
| `/cmd_vel/corridor` | entrée | `geometry_msgs/Twist` | reliable, depth 10 |
| `/cmd_vel/u_turn` | entrée | `geometry_msgs/Twist` | reliable, depth 10 |
| `/cmd_vel` | sortie | `geometry_msgs/Twist` | reliable, depth 10 |
| `/cmd_vel_mux/source` | sortie (débogage) | `std_msgs/String` | transient local, publié à chaque changement |

`/cmd_vel_mux/source` dit ce qui passe : `corridor`, `u_turn`, `demi_tour_simule`, `zero` (stop, feu), `zero_timeout_etat`, `zero_timeout_source`, `zero_etat_inconnu`, `demarrage`, `arret_noeud`.

Remappings à faire dans les launchs : `corridor_follower` `/cmd_vel` → `/cmd_vel/corridor`, serveur `/u_turn` `/cmd_vel` → `/cmd_vel/u_turn`.

Paramètres dans `config/cmd_vel_mux.yaml` : `frequence` (20 Hz), `timeout_etat` (1 s), `timeout_source` (1 s), `demi_tour_simule` (`true`), `vitesse_demi_tour_simule` (1,047 rad/s).

## Plusieurs robots

`ros2 launch trafficbot_decision simulation_deux_robots.launch.py` lance deux robots
dans Gazebo, chacun dans son namespace (`/robot1`, `/robot2`) avec toute sa chaîne :
détecteur vérité terrain, behavior tree, mux, suivi de couloir, serveur `/u_turn`.
Tous les topics des nœuds sont relatifs (`scan`, `cmd_vel`, `decision/state`...),
sauf le feu (`/traffic_light/state`) et les poses Gazebo (`/gazebo/pose_info`), qui
sont partagés. Sans namespace, les noms ne changent pas.

Deux façons de gérer les rencontres, avec les mêmes topics vers l'arbre :

- `coordination:=lidar` (défaut) : un nœud `robots_lidar` par robot, avec son seul LiDAR et son odométrie. Aucune position globale, aucun message entre robots : c'est la version prévue pour les vrais robots.
- `coordination:=gazebo` : un nœud `flotte` (`flotte.py`) lit la pose de tous les robots dans Gazebo et l'action de leur arbre, et réserve les intersections.

| Topic | Type | Sens | Branche de l'arbre |
| --- | --- | --- | --- |
| `flotte/robot_devant` | `std_msgs/Float32` | distance (m) au robot le plus proche dans le cône avant (±35°), -1 si aucun | **Robot trop proche** : `DISTANCE_SECURITE` sous `distance_securite` (0,45 m), reprise au-delà de `distance_reprise` (0,60 m) |
| `flotte/ceder` | `std_msgs/Bool` | l'intersection devant est réservée par l'autre robot | **Intersection occupée** : `CEDER_PASSAGE` |
| `flotte/face_a_face` | `std_msgs/Bool` | face à face dans un couloir, et c'est à ce robot de faire demi-tour | **Cul-de-sac ou face à face** : `DEMI_TOUR` |

### Au LiDAR seul (`robots_lidar.py`)

**Reconnaître un robot.** Le LiDAR (18 cm du sol) touche le haut de l'autre TurtleBot : un amas de rayons étroit (7 à 8 cm, 25 cm au plus), avec un saut d'au moins 15 cm vers plus loin des **deux** côtés. Un mur est continu au moins d'un côté, et le fond d'un cul-de-sac fait toute la largeur du couloir. L'amas doit être vu sur 2 scans. Il est suivi dans le repère de l'odométrie, ce qui donne sa vitesse réelle.

**Règles.**

- **Distance de sécurité** : le robot le plus proche dans le cône avant, mêmes seuils que ci-dessus.
- **Intersection** : à l'entrée, le robot cède tant qu'un autre est au centre ou arrive. Un robot arrêté à l'entrée d'une autre branche (stop, feu) ne bloque pas : on passe après l'avoir vu immobile 1 s, ou 2,5 s s'il est à droite. Ce délai plus long départage deux robots qui s'attendent : celui de droite part le premier.
- **Face à face** : si l'autre est venu vers nous et que les deux sont arrêtés, demi-tour après `delai_face_a_face`. Ce délai doit être **différent sur chaque robot** (2 s pour `robot2`, 12 s pour `robot1` dans le launch), sinon ils font demi-tour ensemble. Sans avoir vu l'autre approcher, il faut 30 s de plus : une file au feu ne fait pas demi-tour.

**Limites.** Les murs (25 cm) sont plus hauts que le LiDAR : un robot qui arrive par le côté n'est vu que depuis l'entrée de l'intersection. Il n'y a plus de « premier arrivé, premier servi ». Tout objet étroit et isolé à hauteur du LiDAR est pris pour un robot. Paramètres dans `config/robots_lidar.yaml`.

### Avec les poses de Gazebo (`flotte.py`)

- **Distance de sécurité** : arrêt derrière l'autre robot, avec hystérésis pour ne pas avancer et freiner à chaque tick. Un robot devant explique aussi le « mur » vu au LiDAR : ce n'est pas un cul-de-sac, on ne fait pas demi-tour.
- **Intersections** : comme un feu virtuel, un robot à la fois. Un robot réserve l'intersection en s'en approchant (à moins de 90 cm du centre, cap vers le centre) et la libère en sortant. Un robot arrêté au stop ou au feu ne réserve pas, et libère l'intersection s'il l'avait réservée en approchant : le stop cède le passage à celui qui arrive par la route prioritaire. Arrivée simultanée : le plus proche du centre passe. Dans une file, seul le robot de tête réserve. On ne fait jamais céder un robot déjà dans l'intersection.
- **Face à face** : le couloir fait 30 cm, deux robots ne peuvent pas s'y croiser. Le moins prioritaire (`robot2`) fait demi-tour, l'autre attend derrière.

Les centres des intersections sont dans `config/flotte.yaml` (repris de `JUNCTIONS`
dans `scripts/gen_circuit.py`) : à mettre à jour si le circuit change. Sur les vrais
robots, les poses viendraient de la localisation de chaque robot au lieu de Gazebo.

## Paramètres

Tous dans `ros2/trafficbot_decision/config/decision.yaml`.

| Paramètre | Défaut | Rôle |
| --- | --- | --- |
| `image_width`, `image_height` | 320 | taille de l'image du détecteur, pour normaliser les boîtes |
| `score_min` | 0.5 | score minimal |
| `aire_min` | 0.02 | seuil « panneau proche », seulement si le détecteur ne donne pas la hauteur des boîtes |
| `distance_armement` | 1.0 m | stop ou feu plus proche que ça : arrêt armé |
| `marge_sans_jonction` | 0.15 m | arrêt de secours après le panneau sans intersection |
| `distance_arret_feu` | 0.50 m | feu : arrêt à cette distance de lui (le voir en entier pendant l'attente) |
| `focale_y` | 1.155 | focale verticale / hauteur de l'image ; remplacée par `/camera/camera_info` |
| `hauteur_stop`, `hauteur_feu` | 0.10 m, 0.125 m | hauteurs réelles, pour la distance |
| `oubli_stop` | 1.0 s | stop non vu pendant ça : le prochain compte |
| `delai_impasse` | 1.0 s | aucune branche autorisée pendant ça avant le demi-tour |
| `images_confirmation` | 3 | images consécutives |
| `duree_stop` | 3.0 s | arrêt au stop |
| `delai_grace_stop` | 5.0 s | stop ignoré après être reparti |
| `distance_mur` | 0.35 m | seuil du mur devant |
| `timeout_feu` | 2.0 s | sans message du feu au-delà, le topic est muet et la vision prend le relais |
| `source_feu` | `topic` | `topic` (feu connecté, vision de secours) ou `vision` (caméra seule) |
| `images_confirmation_vert` | 5 | caméra seule : images consécutives de vert pour repartir |
| `demi_angle_mur_deg` | 20° | cône LiDAR devant le robot |
| `preference_branches` | `[tout_droit, droite, gauche]` | ordre de choix à l'intersection |
| `duree_demi_tour_simule` | 3.0 s | durée simulée tant que `/u_turn` n'existe pas |

`distance_armement`, `marge_sans_jonction` et `distance_mur` seront à vérifier sur le robot réel ; `focale_y` vient de la calibration de la caméra (`camera_info`).

## Code

| Fichier | Rôle |
| --- | --- |
| `contexte.py` | blackboard : entrées, filtrage des détections, prédicats (sans ROS ni py_trees) |
| `arbre.py` | nœuds de l'arbre, `construire_arbre`, `DecisionBT` (tick + sorties) |
| `decision_node.py` | nœud ROS : abonnements, tick à 20 Hz, publications, client `/u_turn` |
| `fake_detections.py` | fausses entrées au clavier pour tester sans caméra |
| `mux.py` | arbitrage de `/cmd_vel` (sans ROS) |
| `cmd_vel_mux.py` | nœud ROS du mux : abonnements, publication à 20 Hz |

## Tester

Prérequis : `sudo apt install ros-humble-py-trees` (ou `pip install py_trees` hors ROS).

La logique se teste sans ROS :

```bash
cd ros2/trafficbot_decision && python3 -m pytest test
```

Avec ROS, sans caméra ni Gazebo :

```bash
colcon build --packages-select trafficbot_interfaces trafficbot_decision
source install/setup.bash

# Terminal 1
ros2 launch trafficbot_decision decision.launch.py
# Terminal 2 : taper des commandes (stop, rouge, feu_rouge, vert, mur, inter on, ouv g,d…)
ros2 run trafficbot_decision fake_detections
# Terminal 3
ros2 topic echo /decision/state
```

Exemple : `stop` fait passer en `ARRET_STOP` puis revenir en `SUIVRE` 3 s plus tard. `interdit_droite`, `sens_interdit c` puis `inter on` donne `CHOIX_BRANCHE` avec `gauche` sur `/traffic/branch_choice`. `ouv g` puis `mur` ne déclenche pas de demi-tour (virage), `ouv aucune` puis `mur` si.

Dans Gazebo, `test/scenarios_gazebo.sh` pose le robot devant le stop de J1, le feu de J2, le sens interdit de J3 et le mur de la voie est (avec et sans ouverture), et affiche les actions choisies.

Simulation complète (Gazebo, détecteur vérité terrain, feu, behavior tree, mux, suivi de couloir et serveur de demi-tour si `trafficbot_lane` est compilé) :

```bash
ros2 launch trafficbot_decision simulation.launch.py
ros2 topic echo /cmd_vel_mux/source   # ce qui commande le robot
```

Le test de bout en bout du mux tourne avec `colcon test --packages-select trafficbot_decision`.

Avec Gazebo, lancer `fake_detections` avec `--ros-args -p publier_scan:=false` pour ne pas écraser le vrai `/scan`. Pour voir l'arbre vivre : `ros2 topic echo /decision/tree --field data` ou un panneau texte dans Foxglove.

## Hors de cette issue

- Prise effective de la branche à l'intersection : #10.
- Publication de `/traffic/openings` par le suivi de couloir : #5.
