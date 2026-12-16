# trafficbot_detection

Détection des panneaux et des feux avec le modèle YOLO de [trafficbot-model](https://github.com/Loren844/trafficbot-model) (`models/` du dépôt, export ONNX) et onnxruntime. Remplace le détecteur vérité terrain de `trafficbot_gazebo` : même topic, même format.

```bash
ros2 launch trafficbot_detection detection.launch.py                      # robot réel
ros2 launch trafficbot_detection detection.launch.py use_sim_time:=true   # Gazebo
ros2 launch trafficbot_decision simulation.launch.py detector:=onnx       # simulation complète
ros2 launch trafficbot_decision simulation.launch.py detector:=onnx precision:=int8 publish_image:=true
```

## Installation

```bash
sudo apt install ros-humble-cv-bridge ros-humble-vision-msgs python3-opencv python3-pip
python3 -m pip install --user --no-deps onnxruntime==1.18.1
cd ~/trafficBot && git lfs install && git lfs pull      # les .onnx sont dans Git LFS
cd ~/ros2_ws && colcon build --symlink-install --packages-select trafficbot_detection
```

onnxruntime n'a pas de paquet apt sous Ubuntu 22.04. La 1.18.1 est la dernière version compilée avec numpy 1.x : elle fonctionne avec le numpy 1.21.5 d'Humble. `--no-deps` évite que pip remplace le numpy du système (onnxruntime ≥ 1.13 demande numpy ≥ 1.21.6 dans ses métadonnées, sans en avoir besoin). Les versions < 1.14 ne chargent pas les modèles (opset 18).

Le nœud trouve `models/` en remontant depuis son propre fichier : avec `--symlink-install`, il pointe vers le dépôt. Sinon, passer `models_dir:=/chemin/vers/trafficBot/models`.

## Topics

| Topic | Type | Sens | Contenu |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | entrée, QoS capteur, profondeur 1 | image caméra (une image est sautée si l'inférence est en retard) |
| `/traffic/detections` | `vision_msgs/Detection2DArray` | sortie, à chaque image | une `Detection2D` par panneau, en-tête de l'image |
| `/traffic/detections/image` | `sensor_msgs/Image` | sortie si `publish_image` | image caméra avec les boîtes |

Format de `/traffic/detections`, identique au détecteur vérité terrain (`docs/BEHAVIOR_TREE.md`) :

- classe dans `results[0].hypothesis.class_id`, avec les noms de la décision : `stop`, `sens_interdit`, `interdit_gauche`, `interdit_droite`, `feu_rouge`, `feu_vert` ;
- score du modèle dans `results[0].hypothesis.score` ;
- boîte en pixels de l'image d'entrée du détecteur vue par la décision : image caméra **étirée** en 320 × 320 (`input_mode: stretch`, comme `ground_truth_detector.py`) ;
- `Detection2D.id` = nom anglais de `labels.txt` (débogage).

## Principe

Calcul dans `trafficbot_detection/yolo.py`, sans dépendance à ROS (testé par `test/test_yolo.py`).

1. **Letterbox** de l'image caméra (640 × 480) en 320 × 320 : échelle 0,5, bandes grises (114) de 40 px en haut et en bas, comme Ultralytics. C'est l'entrée attendue par le modèle (`models/README.md`) : `1×3×320×320` float32 RGB dans [0, 1].
2. **Inférence** onnxruntime (CPU par défaut, paramètre `providers`). Sortie `(1, 4 + 6, 2100)` : `cx, cy, w, h` en pixels de l'entrée, puis un score par classe.
3. **Décodage** : meilleure classe de chaque ancre, gardée si son score ≥ `score_min` (0,25), puis **NMS** par classe (IoU 0,45).
4. **Changement de repère** : letterbox → image caméra → image étirée 320 × 320 publiée. Les boîtes du modèle et celles du détecteur vérité terrain sont donc comparables directement.

La décision filtre ensuite elle-même (score ≥ 0,5, aire, 3 images consécutives).

## Paramètres (`config/detection.yaml`)

| Paramètre | Défaut | Rôle |
| --- | --- | --- |
| `release` | `v1_yolo11n_320` | dossier du modèle dans `models/` |
| `precision` | `fp32` | `fp32`, `fp16` ou `int8` : charge `models/<release>/<precision>.onnx` |
| `models_dir` | `''` | dossier `models/` ; vide : cherché en remontant depuis le module |
| `score_min` | 0.25 | score minimal d'une détection publiée |
| `iou` | 0.45 | seuil de la NMS |
| `max_det` | 20 | détections maximales par image |
| `providers` | `['CPUExecutionProvider']` | fournisseurs onnxruntime |
| `threads` | 2 | threads onnxruntime (0 : tous les cœurs) |
| `spin_wait` | false | attente active des threads onnxruntime entre deux images |
| `class_map` | voir le fichier | `nom_labels.txt:classe_publiée` |
| `input_width`, `input_height`, `input_mode` | 320, 320, `stretch` | repère des boîtes publiées |
| `max_rate_hz` | 10 | inférences par seconde au plus (0 : chaque image) ; les autres images sont ignorées |
| `publish_image` | false | publier l'image annotée |
| `stats_every` | 100 | log de la latence (moyenne / p95 en ms) toutes les N images |

## Mesures en simulation (PC, CPU x86, onnxruntime 1.18.1)

Comparaison au détecteur vérité terrain lancé en parallèle (même image, boîtes appariées par IoU) :

| Situation | Classe | Rappel | Score moyen | IoU moyen |
| --- | --- | --- | --- | --- |
| J1, départ par défaut | stop | 100 % | 0,80 | 0,90 |
| J2, feu | feu_rouge / feu_vert | 100 % / 100 % | 0,91 / 0,90 | 0,93 / 0,91 |
| J3, arrêté devant le sens interdit | sens_interdit | 100 % | 0,92 | 0,96 |

Avec `detector:=onnx`, la décision passe `SUIVRE -> ARRET_STOP -> SUIVRE` au stop de J1 et `ATTENTE_FEU` au feu rouge de J2, en fp32, fp16 et int8.

Le modèle voit aussi des panneaux que la vérité terrain ignore exprès (plus loin que 1 m, vus de biais ou coupés au bord de l'image). Quelques fausses détections `feu_rouge` restent sous 0,5 sur les murs au bord de l'image.

Latence par image dans la simulation (Gazebo tourne sur le même PC), en ms, moyenne / p95 :

| Précision | Inférence | Total (pré + inférence + post) |
| --- | --- | --- |
| fp32 | 15 / 20 | 17 / 23 |
| fp16 | 31 / 44 | 34 / 46 |
| int8 | 31 / 46 | 33 / 49 |

**CPU.** Par défaut, onnxruntime prend tous les cœurs et ses threads tournent à vide entre deux images : ~450 % de CPU pour une caméra à 25 Hz. En simulation, cela affamait Gazebo, le suivi de couloir et la décision (commandes en retard, le mux coupait le moteur, le robot tournait sur place au carrefour J2). D'où `threads: 2` et `spin_wait: false` : même latence (~31 ms), ~110 % de CPU. De plus, le modèle ne tourne que sur 10 images par seconde (`max_rate_hz`) au lieu des 25-30 de la caméra : la décision confirme un panneau sur 3 détections consécutives, soit 0,3 s, ce qui suffit à 0,12 m/s (3,6 cm parcourus).

Sur CPU x86, fp16 et int8 sont plus lents que fp32 (fp16 émulé, int8 en QDQ) : garder fp32 sur PC. Les autres formats (TFLite, Hailo) visent le robot.
