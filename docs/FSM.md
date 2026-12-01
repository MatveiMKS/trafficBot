# Machine à états de décision (FSM)

Le paquet `trafficbot_decision` décide à chaque instant ce que le robot doit faire face au code de la route. Il lit les détections de panneaux, l'état du feu connecté, le LiDAR et un signal d'intersection venant du suivi de ligne, puis publie son état, la branche à prendre et les branches interdites.

Ce document est le contrat entre la FSM et les autres paquets. Les noms de topics marqués *proposé* restent à valider en groupe.

## Vue d'ensemble

```mermaid
flowchart LR
    cam[Caméra<br>/camera/image_raw] --> det[trafficbot_detection]
    det -- /traffic/detections --> fsm[trafficbot_decision]
    feu[Feu connecté] -- /traffic_light/state --> fsm
    lidar[LiDAR] -- /scan --> fsm
    lane[trafficbot_lane<br>suivi de ligne] -- /traffic/at_intersection --> fsm
    fsm -- /fsm/state --> lane
    fsm -- /traffic/branch_choice --> lane
    fsm -- /traffic/forbidden_branches --> lane
    fsm -- action /u_turn --> ut[serveur de demi-tour]
    lane -- /cmd_vel --> robot[Robot]
```

La FSM ne publie pas sur `/cmd_vel` : le suivi de ligne garde la commande et obéit à `/fsm/state`. La règle d'arbitrage exacte est l'objet de l'issue 3.1 (#9).

## États

| État | Ce que fait le robot | Qui commande `/cmd_vel` |
| --- | --- | --- |
| `SUIVRE` | suit la voie | suivi de ligne |
| `ARRET_STOP` | arrêté 3 s au panneau stop | personne (vitesse nulle) |
| `ATTENTE_FEU` | arrêté au feu rouge ou orange | personne (vitesse nulle) |
| `CHOIX_BRANCHE` | traverse l'intersection par la branche publiée | suivi de ligne, branche imposée |
| `DEMI_TOUR` | pivote de 180° | serveur de l'action `/u_turn` |

## Diagramme

```mermaid
stateDiagram-v2
    [*] --> SUIVRE

    SUIVRE --> ARRET_STOP : stop proche et confirmé<br>(hors délai de grâce)
    ARRET_STOP --> SUIVRE : 3 s écoulées

    SUIVRE --> ATTENTE_FEU : feu proche et état rouge ou orange
    ATTENTE_FEU --> SUIVRE : état vert

    SUIVRE --> CHOIX_BRANCHE : at_intersection = true<br>et au moins une branche autorisée
    CHOIX_BRANCHE --> SUIVRE : at_intersection = false
    CHOIX_BRANCHE --> ARRET_STOP : stop proche
    CHOIX_BRANCHE --> ATTENTE_FEU : feu rouge proche

    SUIVRE --> DEMI_TOUR : mur à moins de 35 cm<br>ou toutes les branches interdites
    ARRET_STOP --> DEMI_TOUR : mur
    ATTENTE_FEU --> DEMI_TOUR : mur
    CHOIX_BRANCHE --> DEMI_TOUR : mur
    DEMI_TOUR --> SUIVRE : action /u_turn terminée
```

## Transitions et priorités

À chaque cycle (20 Hz), la FSM évalue les conditions dans cet ordre et prend la première vraie :

1. **Mur devant** (distance LiDAR minimale dans un cône de ±20° < `distance_mur`) : `DEMI_TOUR`, depuis n'importe quel état sauf `DEMI_TOUR`.
2. **États qui attendent leur propre fin** :
   - `DEMI_TOUR` : reste jusqu'à la fin de l'action `/u_turn`.
   - `ARRET_STOP` : reste `duree_stop` secondes.
   - `ATTENTE_FEU` : reste jusqu'à ce que `/traffic_light/state` vaille `vert`.
3. **Feu bloquant** : un feu (`feu_rouge` ou `feu_vert`) est proche et le topic du feu vaut `rouge` ou `orange` : `ATTENTE_FEU`.
4. **Stop** : un `stop` est proche et le robot n'est pas dans le délai de grâce : `ARRET_STOP`.
5. **Intersection** : si `/traffic/at_intersection` vaut `true`, `CHOIX_BRANCHE` s'il reste une branche autorisée, sinon `DEMI_TOUR`. On ressort de `CHOIX_BRANCHE` quand il repasse à `false`.
6. Sinon : `SUIVRE`.

Priorité résultante : **mur > feu > stop > intersection > suivi**.

## Filtrage des détections

Une détection seule ne déclenche rien. Une classe est prise en compte si :

- son score est au moins `score_min` (0,5) ;
- elle apparaît sur `images_confirmation` (3) messages consécutifs ;
- pour le stop et le feu, elle est **proche** : aire de la boîte au moins `aire_min` (2 %) de l'image.

Les interdictions sont mémorisées dès qu'elles sont confirmées, même de loin, car on les voit avant d'arriver à l'intersection.

### Délai de grâce du stop

Quand le robot repart d'un stop, le panneau est souvent encore dans l'image. Pendant `delai_grace_stop` (5 s) après la sortie de `ARRET_STOP`, les stops sont ignorés.

### Le feu

Le topic `/traffic_light/state` fait foi pour la couleur : la vision confond facilement rouge et vert. La vision sert à savoir que le robot est **arrivé** au feu (boîte proche). Si le topic n'a encore rien publié, on se rabat sur la classe vue (`feu_rouge`). L'orange est traité comme le rouge.

## Branches interdites

| Panneau | Branche interdite |
| --- | --- |
| `interdit_gauche` | `gauche` |
| `interdit_droite` | `droite` |
| `sens_interdit` | la branche où il est posé, déduite de sa position dans l'image : tiers gauche → `gauche`, tiers central → `tout_droit`, tiers droit → `droite` |

Hypothèse à valider : le panneau `sens_interdit` est posé à l'entrée de la branche qu'il interdit, visible depuis l'approche de l'intersection.

À l'entrée dans `CHOIX_BRANCHE`, la FSM prend la première branche autorisée dans l'ordre `preference_branches` (`tout_droit`, `droite`, `gauche` par défaut) et la publie. Si toutes sont interdites, elle déclenche un demi-tour. La liste des interdictions est vidée en sortie d'intersection et après un demi-tour.

## Interfaces

### Entrées

| Topic | Type | Produit par | Usage |
| --- | --- | --- | --- |
| `/traffic/detections` | `vision_msgs/Detection2DArray` | `trafficbot_detection` | panneaux et feux ; classe dans `results[i].hypothesis.class_id`, boîte en pixels de l'image d'entrée du détecteur (320×320) |
| `/traffic_light/state` | `std_msgs/String` | feu connecté | `rouge`, `orange`, `vert` |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR | mur devant le robot |
| `/traffic/at_intersection` (*proposé*) | `std_msgs/Bool` | `trafficbot_lane` | `true` quand le robot entre dans l'intersection, `false` quand il en sort |

Comment le suivi de ligne sait qu'il est à l'intersection reste à décider (élargissement de la zone blanche, ligne d'arrêt transversale, marqueur ArUco…). La FSM n'a besoin que de ce booléen.

### Sorties

| Topic | Type | QoS | Contenu |
| --- | --- | --- | --- |
| `/fsm/state` (*proposé*) | `std_msgs/String` | transient local | nom de l'état courant, publié à chaque transition |
| `/traffic/branch_choice` (*proposé*) | `std_msgs/String` | transient local | `gauche`, `tout_droit` ou `droite`, publié en entrant dans `CHOIX_BRANCHE` |
| `/traffic/forbidden_branches` (*proposé*) | `std_msgs/String` | transient local | branches interdites séparées par des virgules (`droite,tout_droit`), vide si aucune |

`/traffic/branch_choice` ne contient jamais une branche interdite. `/traffic/forbidden_branches` est publié en plus pour le débogage et pour que le suivi de ligne (#10) puisse vérifier.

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

La FSM envoie le but en entrant dans `DEMI_TOUR` et revient à `SUIVRE` quand le résultat arrive. Tant que le serveur (#8) n'existe pas, elle simule une manœuvre de `duree_demi_tour_simule` secondes.

## Paramètres

Tous dans `ros2/trafficbot_decision/config/decision.yaml`.

| Paramètre | Défaut | Rôle |
| --- | --- | --- |
| `image_width`, `image_height` | 320 | taille de l'image du détecteur, pour normaliser les boîtes |
| `score_min` | 0.5 | score minimal |
| `aire_min` | 0.02 | seuil « panneau proche » |
| `images_confirmation` | 3 | images consécutives |
| `duree_stop` | 3.0 s | arrêt au stop |
| `delai_grace_stop` | 5.0 s | stop ignoré après être reparti |
| `distance_mur` | 0.35 m | seuil du mur |
| `demi_angle_mur_deg` | 20° | cône LiDAR devant le robot |
| `preference_branches` | `[tout_droit, droite, gauche]` | ordre de choix à l'intersection |
| `duree_demi_tour_simule` | 3.0 s | durée simulée tant que `/u_turn` n'existe pas |

`aire_min` et `distance_mur` seront à recalibrer en simulation puis sur le robot réel.

## Tester

La logique (`fsm_core.py`) est séparée du nœud ROS et se teste sans ROS :

```bash
cd ros2/trafficbot_decision && python3 -m pytest test
```

Avec ROS, sans caméra ni Gazebo :

```bash
colcon build --packages-select trafficbot_interfaces trafficbot_decision
source install/setup.bash

# Terminal 1
ros2 launch trafficbot_decision decision.launch.py
# Terminal 2 : taper des commandes (stop, rouge, feu_rouge, vert, mur, inter on…)
ros2 run trafficbot_decision fake_detections
# Terminal 3
ros2 topic echo /fsm/state
```

Exemple : `stop` fait passer en `ARRET_STOP` puis revenir en `SUIVRE` 3 s plus tard. `interdit_droite`, `sens_interdit c` puis `inter on` donne `CHOIX_BRANCHE` avec `gauche` sur `/traffic/branch_choice`.

Avec Gazebo, lancer `fake_detections` avec `--ros-args -p publier_scan:=false` pour ne pas écraser le vrai `/scan`.

## Hors de cette issue

- Arbitrage de `/cmd_vel` entre la FSM et le suivi de ligne : #9.
- Prise effective de la branche à l'intersection : #10.
- Serveur de l'action `/u_turn` : #8.
