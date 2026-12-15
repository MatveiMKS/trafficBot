# trafficBot

Projet du cours Systèmes intelligents autonomes (Polytech, 2026-2027).

Un TurtleBot3 Burger suit un circuit routier miniature et applique ces règles : stop (arrêt de 3 s), sens interdit, panneaux d'interdictions de tourner à gauche et à droite, feu tricolore connecté, et demi-tour quand un mur bloque la voie. Le code est développé avec ROS2, testé dans Gazebo, puis exécuté sur le robot.

Le modèle de détection des panneaux vient du dépôt [trafficbot-model](https://github.com/Loren844/trafficbot-model) (cours Edge AI).

## Modèles (`models/`)

Le dossier `models/` est une copie en lecture seule de [`trafficbot-model/models`](https://github.com/Loren844/trafficbot-model/tree/main/models) (branche `main`). Le workflow [`sync-models`](.github/workflows/sync-models.yml) le met à jour toutes les heures et committe sur `main` seulement si quelque chose a changé. Pour une mise à jour immédiate : onglet **Actions** > **Sync models from trafficbot-model** > **Run workflow**.

- Ne pas modifier `models/` ici : la synchro écrase tout changement local. Publier les modèles dans trafficbot-model.
- Les fichiers `*.pt`, `*.onnx`, `*.tflite` et `*.hef` sont stockés avec Git LFS : `git lfs install` une fois, puis `git lfs pull`.
- Le nœud de détection charge `models/<release>/<précision>.<extension>` et lit les classes dans `models/labels.txt` (voir `models/README.md`).

## Matériel

- TurtleBot3 Burger (Raspberry Pi 4, LiDAR LDS)
- Raspberry Pi Camera

## Environnement

- Ubuntu 22.04
- ROS2 Humble
- Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`)
- Gazebo (`ros_gz`)
- Paquets TurtleBot3 de ROBOTIS (branche `humble`)

L'installation suit le dépôt du cours : [gerald-rocher/Turtlebot3](https://github.com/gerald-rocher/Turtlebot3).

```bash
export TURTLEBOT3_MODEL=burger
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

## Topics ROS2 prévus

| Topic | Type | Rôle |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | image de la caméra |
| `/traffic/detections` | `vision_msgs/Detection2DArray` | panneaux et feux détectés |
| `/traffic_light/state` | `std_msgs/String` | état du feu connecté (`rouge`, `vert`) |
| `/cmd_vel` | `geometry_msgs/Twist` | commande de vitesse |

## Documentation

- [docs/SCOPE.md](docs/SCOPE.md) : périmètre, interfaces, jalons, répartition
- [docs/BEHAVIOR_TREE.md](docs/BEHAVIOR_TREE.md) : behavior tree de décision (arbre, priorités, topics)

## Conventions de commit

Les messages suivent [Conventional Commits](https://www.conventionalcommits.org/fr/v1.0.0/) :

```
<type>(<portée>): <description>
```

- `type` : voir le tableau ci-dessous.
- `portée` : optionnelle, la partie du dépôt concernée (par exemple `gazebo`, `fsm`, `detection`, `feu`, `launch`).
- `description` : à l'impératif, en minuscules, sans point final, 72 caractères maximum.
- Un changement incompatible est signalé par `!` après le type (`feat!: ...`) ou par une ligne `BREAKING CHANGE:` dans le corps.

| Type | Usage |
| --- | --- |
| `feat` | nouvelle fonctionnalité |
| `fix` | correction de bug |
| `docs` | documentation uniquement |
| `refactor` | modification du code sans changement de comportement |
| `test` | ajout ou modification de tests |
| `perf` | amélioration des performances |
| `build` | dépendances, configuration de build |
| `chore` | maintenance (fichiers ignorés, scripts annexes) |

Exemples :

```
feat(fsm): ajouter l'arrêt de 3 s au panneau stop
fix(gazebo): corriger la position du feu dans le monde du circuit
docs: ajouter le schéma des topics au README
```
