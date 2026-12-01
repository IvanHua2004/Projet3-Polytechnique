# INF3995 — Équipe 102 (Homble)

Système d'exploration autonome, de cartographie collaborative et de supervision multi-robots pour quadrupèdes **Unitree Go2**, réunissant une **station au sol Web** (Angular 22 + Flask/Socket.IO + Ollama) et une **couche d'autonomie ROS 2 Jazzy** simulée sous **Gazebo Harmonic**.

---

## Table des matières

1. [Vue d'ensemble et architecture](#1-vue-densemble-et-architecture)
2. [Structure du dépôt](#2-structure-du-dépôt)
3. [Démarrage rapide (tout le système en une commande — R.C.2)](#3-démarrage-rapide-tout-le-système-en-une-commande--rc2)
4. [Fonctionnalités principales](#4-fonctionnalités-principales)
5. [Documentation détaillée par sous-système](#5-documentation-détaillée-par-sous-système)
6. [Conventions de codage et qualité logicielle (R.Q.1)](#6-conventions-de-codage-et-qualité-logicielle-rq1)
7. [Heuristiques d'utilisabilité de Nielsen (R.C.4)](#7-heuristiques-dutilisabilité-de-nielsen-rc4)
8. [Stratégie de tests et intégration continue (R.Q.2)](#8-stratégie-de-tests-et-intégration-continue-rq2)

---

## 1. Vue d'ensemble et architecture

Le système est divisé en deux piles conteneurisées indépendantes communiquant exclusivement par WebSocket via `rosbridge_server` (port `9090`, protégé par liste blanche) :

- **Station au sol (`website/`)** :
  - **Frontend Angular 22** servi par Nginx sur le port `8080` : contrôle de flotte, suivi temps réel ($\ge$ 1 Hz), carte interactive (fusion SLAM, zone de sécurité R.F.19, planification de trajectoires manuelles R.F.13 et choix parmi 3 chemins A* R.F.14, injection d'obstacles simulés R.F.18), historique et rejeu de missions (R.F.12, R.F.17, R.C.1), analyses comparatives multi-missions (R.F.16) et boîte de commandes en langage naturel (R.F.21).
  - **Backend Python Flask + Flask-SocketIO** sur le port `5050` : API REST `/api/*`, diffusion temps réel Socket.IO vers tous les navigateurs connectés, client ROS `roslibpy`, planificateur de variantes A* (`path_planner.py`), persistance TinyDB (`missions.json`, `alerts.json`, `geofence.json`) et traducteur langage naturel (`nl_translator.py`, `command_executor.py`).
  - **Modèle de langage local Ollama** sur le port `11434` (`qwen2.5:3b`) : traduction locale hors ligne d'instructions en français ou en anglais vers un plan d'actions validé par schéma et confirmé par l'opérateur avant exécution.
- **Couche d'autonomie et simulation (`robot/`)** :
  - **ROS 2 Jazzy Jalisco** sous Ubuntu 24.04 avec **Gazebo Harmonic (`gz sim 8`)** et le contrôleur de locomotion quadrupède **CHAMP**.
  - Chaque robot (`go2_1`, `go2_2`, …) dispose de son espace de noms isolé : gestionnaire d'états et de batterie (`go2_state_manager`), passerelle de mission (`go2_controller`), exploration par frontières coordonnée (`go2_self_exploration`), odométrie lidar-inertielle (`rko_lio` + EKF), cartographie `slam_toolbox`, navigation **Nav2** (`SmacPlanner2D` A* + `MPPIController`) enrichie de couches de sécurité (`CliffLayer`, `GeofenceLayer`, `Escape`), garde anti-chute caméra de profondeur D455 (`cliff_guard`) et fusion de cartes multi-robots (`map_merger` sur `/map`).

Le diagramme source de l'architecture globale se trouve dans [`architecture.mmd`](architecture.mmd) (et ses déclinaisons détaillées dans [`robot/docs/architecture/`](robot/docs/architecture/) et [`website/docs/architecture/`](website/docs/architecture/)).

---

## 2. Structure du dépôt

```text
INF3995-102/
├── README.md                        # Vue d'ensemble, démarrage, R.Q.1, R.C.4, R.Q.2
├── CONTRIBUTING.md                  # Gestion des branches, Conventional Commits, revues et MR
├── DEMOS.md                         # Liens vers les vidéos de démonstration des requis
├── RQ1_CODE_QUALITY_AUDIT.md        # Journal d'audit de qualité du code (R.Q.1)
├── architecture.mmd                 # Diagramme Mermaid global du système
├── docker-compose.yml               # Lancement unifié station au sol + simulation multi-robots
├── docker-compose.gpu.yml           # Surcharge d'accélération matérielle OpenGL (DRI)
├── .gitlab-ci.yml                   # Pipeline CI/CD GitLab (quality, verify, package)
├── robot/                           # Pile ROS 2 Jazzy + Gazebo Harmonic
│   ├── README.md                    # Guide complet simulation, lancement et outils d'essai
│   ├── docs/                        # Guides techniques (navigation, SLAM, pont Web, etc.)
│   │   └── architecture/            # Sources Mermaid (.mmd) global / autonomie / simulation
│   └── ws/src/                      # Espace de travail colcon (paquets ROS 2)
│       ├── go2_bringup/             # Fichiers de lancement unifiés (sim, slam, nav, exploration)
│       ├── go2_controller/          # Passerelle node_controller et contrôleur d'articulations sérialisé
│       ├── go2_msgs/                # Messages (.msg) et services (.srv) personnalisés
│       ├── go2_nav/                 # Configuration Nav2/SLAM, fusion de cartes, falaises, geofence, escape
│       ├── go2_self_exploration/    # Exploration autonome par frontières multi-robots
│       ├── go2_sim_tools/           # Pont d'obstacles dynamiques, relais d'horloge et bancs d'essai
│       ├── go2_sim_world/           # Mondes SDF (arena, tunnels) et générateur procédural (R.C.3)
│       ├── go2_state_manager/       # Machine à états, batterie, retour base, trajectoires, identification
│       └── unitree_go2_ros2/        # Code amont vendored (URDF Go2, CHAMP, configuration Gazebo)
└── website/                         # Station au sol Web
    ├── README.md                    # Guide d'utilisation et d'architecture de la station au sol
    ├── LINTING.md                   # Commandes de vérification statique frontend et backend
    ├── docker-compose.yml           # Conteneurs frontend (8080), backend (5050) et ollama (11434)
    ├── docker-compose.nvidia.yml    # Accélération GPU NVIDIA optionnelle pour Ollama
    ├── backend/                     # Serveur Python Flask + Socket.IO + roslibpy + TinyDB
    ├── frontend/                    # Application Web opérateur Angular 22 + TypeScript + Vitest
    └── docs/                        # Contrat d'API (api-contract.md) et diagrammes (.mmd)
```

---

## 3. Démarrage rapide (tout le système en une commande — R.C.2)

### Prérequis hôte

- **Linux avec serveur graphique X11** (pour l'ouverture des fenêtres Gazebo et RViz)
- **Docker** avec le greffon **Docker Compose v2**
- Pilote GPU fonctionnel recommandé (`/dev/dri/renderD128` pour OpenGL matériel dans Gazebo ; NVIDIA Container Toolkit optionnel pour accélérer Ollama)

Aucune installation locale de ROS 2, Gazebo, Node.js ou Python n'est requise sur la machine hôte.

### Configuration initiale unique (`.env`)

Générez une seule fois les fichiers `robot/.env` et `.env` à la racine afin d'associer votre `UID`/`GID` et vos groupes graphiques (`render`, `video`, et GPU NVIDIA le cas échéant) :

```bash
cd robot
{ printf 'UID=%s\nGID=%s\n' "$(id -u)" "$(id -g)"
  if [ -e /dev/dri/renderD128 ]; then
    printf 'COMPOSE_FILE=docker-compose.yml:docker-compose.gpu.yml\n'
    printf 'RENDER_GID=%s\n' "$(getent group render | cut -d: -f3)"
    printf 'VIDEO_GID=%s\n'  "$(getent group video  | cut -d: -f3)"
  else
    printf 'COMPOSE_FILE=docker-compose.yml\n'
  fi; } > .env
if command -v nvidia-smi > /dev/null && nvidia-smi -L > /dev/null 2>&1 &&
   command -v nvidia-ctk > /dev/null; then
  sed '/^COMPOSE_FILE=/s|$|:website/docker-compose.nvidia.yml|' .env > ../.env
else
  cp .env ../.env
fi
cd ..
```

### Lancement complet

Depuis la racine du dépôt :

```bash
docker compose up
```

Cette commande unique compile et démarre :
1. **Ollama (`:11434`)** et télécharge automatiquement le modèle local `qwen2.5:3b` lors du premier lancement (mis en cache dans un volume Docker) ;
2. **Backend Flask (`http://localhost:5050`)** connecté à `rosbridge` et à Ollama ;
3. **Frontend Angular (`http://localhost:8080`)** accessible depuis tout appareil du réseau local (ordinateur, tablette, téléphone — R.F.10) ;
4. **Simulation ROS 2 / Gazebo (`go2_robot`)** compilant l'espace `colcon` puis lançant deux robots (`go2_1`, `go2_2`) dans un monde généré aléatoirement (R.C.3), avec SLAM, Nav2, fusion de cartes et `rosbridge` (`:9090`).

Variantes utiles :

```bash
# Un seul robot
LAUNCH_ARGS="num_robots:=1" ROBOT_IDS=go2_1 docker compose up

# Mode sans interface graphique Gazebo/RViz (serveur ou CI)
LAUNCH_ARGS="gui:=false rviz:=false" docker compose up -d

# Monde de galeries et pentes du cours (tunnels.sdf)
LAUNCH_ARGS="world:=/home/ws/src/go2_sim_world/worlds/tunnels.sdf world_init_x:=-8.8 world_init_y:=14.4" docker compose up -d

# Réinitialiser uniquement la simulation sans couper les conteneurs
docker compose run --rm reset

# Arrêter proprement l'ensemble du système
docker compose down
```

---

## 4. Fonctionnalités principales

| Domaine | Capacités implémentées |
|---|---|
| **Contrôle de flotte et états (R.F.1–R.F.3)** | Identification physique par roulis du tronc 3 s (`IDENTIFYING`), lancement et arrêt d'urgence en $< 1\text{ s}$, télémétrie d'état/batterie/position diffusée en temps réel ($\ge 1\text{ Hz}$). |
| **Exploration et cartographie (R.F.4, R.F.5, R.F.8)** | Exploration autonome par frontières sans collision, coordination inter-robots (`/exploration_goals`, `/exploration_drops`), filtrage mutuel des scans (`robot_scan_filter`) et fusion de cartes en direct (`map_merger` sur `/map`). |
| **Retour à la base et batterie (R.F.6, R.F.7)** | Retour automatique ou manuel à moins de $1\text{ m}$ du point de départ ; seuil de batterie configurable (défaut $30\,\%$) entraînant le retour coordonné de toute la flotte. |
| **Interface multi-appareils et historique (R.F.10, R.F.12, R.F.16, R.F.17, R.C.1)** | Interface Web responsive ; historique persistant triable (date, durée, robots, distance), rejeu des cartes enregistrées, journaux de débogage sur demande et page **Analyses** comparant vitesse d'exploration ($\text{m}^2/\text{min}$) et autonomie énergétique ($\text{m}/\%$). |
| **Planification interactive et sécurité (R.F.13, R.F.14, R.F.18, R.F.19)** | Trajectoires par points de passage, génération et sélection parmi 3 chemins candidats A* distincts, zone de sécurité rectangulaire de flotte (*geofencing*), ajout/retrait d'obstacles en direct et arrêt réflexe devant les vides (`cliff_guard`) ou après chute IMU (`SafetyAlert`). |
| **Commandes en langage naturel (R.F.21)** | Saisie libre FR/EN traduite localement par Ollama (`qwen2.5:3b`) en séquences d'actions (`start_mission`, `stop_mission`, `return_to_base`, `identify`, `wait`, `open_page`) soumises à validation explicite de l'opérateur. |
| **Mondes aléatoires (R.C.3)** | Générateur procédural `generate_world.py` garantissant $\ge 3$ murs intérieurs, $100\,\%$ d'espace atteignable par inondation et reproductibilité exacte par graine (`seed`). |

---

## 5. Documentation détaillée par sous-système

- **Contributions et flux Git** : [`CONTRIBUTING.md`](CONTRIBUTING.md)
- **Démonstrations vidéo** : [`DEMOS.md`](DEMOS.md)
- **Robotique et simulation (`robot/`)** :
  - [`robot/README.md`](robot/README.md) — Installation, lancement, téléopération et outils de test (`go_to`, `map_world`, `compare_maps`, `obstacle_trial`, `obstacle_drop`)
  - [`robot/docs/development.md`](robot/docs/development.md) — Architecture des paquets ROS 2, compilation `colcon`, conventions C++/Python, linters, tests unitaires et patchs amont
  - [`robot/docs/navigation.md`](robot/docs/navigation.md) — Navigation A*/MPPI, exploration autonome, garde anti-falaise (`cliff_guard`), zone de sécurité (`GeofenceLayer`), recouvrement `Escape` et évitement d'obstacles dynamiques
  - [`robot/docs/nav2-settings.md`](robot/docs/nav2-settings.md) — Justification expérimentale de chaque paramètre de `nav2_params.yaml`
  - [`robot/docs/mapping.md`](robot/docs/mapping.md) — Fonctionnement de `slam_toolbox`, fermeture de boucles, odométrie lidar `rko_lio`, fusion `map_merger` et sauvegarde de cartes
  - [`robot/docs/multi-robot.md`](robot/docs/multi-robot.md) — Isolation par espaces de noms `go2_N`, arbre TF partagé, filtrage laser inter-robots et `SerializedJointTrajectoryController`
  - [`robot/docs/random-worlds.md`](robot/docs/random-worlds.md) — Génération procédurale de mondes de test et garanties géométriques (R.C.3)
  - [`robot/docs/web-bridge.md`](robot/docs/web-bridge.md) — Pont WebSocket `rosbridge`, rôles de `state_manager` et `node_controller`, identification et ajout de comportements
  - [`robot/docs/troubleshooting.md`](robot/docs/troubleshooting.md) — Diagnostic des pannes courantes (Gazebo, DDS Fast-RTPS, rendu OpenGL, Nav2, AppArmor)
- **Station au sol Web (`website/`)** :
  - [`website/README.md`](website/README.md) — Architecture, démarrage et tests de la station au sol (Angular, Flask, Ollama)
  - [`website/docs/api-contract.md`](website/docs/api-contract.md) — Contrat complet REST HTTP, événements temps réel Socket.IO et services/topics ROS 2 `rosbridge`
  - [`website/LINTING.md`](website/LINTING.md) — Vérification du style et du formatage frontend et backend
  - [`website/frontend/README.md`](website/frontend/README.md) — Développement, scripts et tests unitaires Angular / Vitest

---

## 6. Conventions de codage et qualité logicielle (R.Q.1)

L'ensemble du code suit exclusivement des conventions de codage reconnues et vérifiées automatiquement par des outils d'analyse statique :

### 1. ROS 2 — C++17 (`robot/ws/src/`)

- **Guide de style officiel :** [ROS 2 C++ Style Guide](https://docs.ros.org/en/rolling/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html) (dérivé du [Google C++ Style Guide](https://google.github.io/styleguide/cppguide.html)).
- **Outils de vérification :** `ament_cpplint`, `ament_uncrustify`, `ament_lint_cmake`, `ament_xmllint` (exécutés via `colcon test`).
- **Règles clés :**
  - Indentation à 2 espaces, largeur maximale de 100 colonnes, accolades ouvrantes des fonctions/classes sur leur propre ligne ;
  - `PascalCase` pour les classes/structures/énumérations, `snake_case` pour les fichiers, fonctions, méthodes et variables, `snake_case_` (suffixe `_`) pour les attributs privés, `CAPITALS_WITH_UNDERSCORES` pour les constantes ;
  - Aucun `using namespace std;` dans les fichiers d'en-tête ;
  - Garde d'en-tête normalisée sur `#pragma once` dans les paquets du projet (voir [`robot/docs/development.md`](robot/docs/development.md#naming-conventions)).

### 2. ROS 2 (lancement/outils) et Backend Flask — Python (`robot/ws/src/`, `website/backend/`)

- **Guides de style officiels :** [PEP 8 — Style Guide for Python Code](https://peps.python.org/pep-0008/) et [Google Python Style Guide](https://google.github.io/styleguide/pyguide.html) (notamment pour les docstrings et annotations de types).
- **Outils de vérification :**
  - Backend Flask : [`ruff`](https://docs.astral.sh/ruff/) (`python -m ruff check .`, configuré dans [`website/backend/pyproject.toml`](website/backend/pyproject.toml)) ;
  - Paquets ROS 2 Python : `ament_flake8` (avec [`robot/ws/src/ament_flake8.ini`](robot/ws/src/ament_flake8.ini)) et `ament_pep257`.
- **Exceptions documentées des linters ROS 2 :**
  - `Q000` dans `ament_flake8.ini` : autorise les guillemets doubles standards en Python sans conflit avec `flake8-quotes` ;
  - `--add-ignore D213` pour `ament_pep257` : résout l'exclusion mutuelle entre `D212` et `D213` en conservant le résumé de docstring sur la première ligne (`D212`).

### 3. Frontend Web — Angular 22 / TypeScript (`website/frontend/`)

- **Guides de style officiels :** [Angular Style Guide](https://angular.dev/style-guide) et [Google TypeScript Style Guide](https://google.github.io/styleguide/tsguide.html).
- **Outils de vérification :** `eslint` avec `@angular-eslint` et `typescript-eslint` (`npm run lint`, zéro avertissement toléré — [`website/frontend/eslint.config.js`](website/frontend/eslint.config.js)) et `prettier` ([`website/frontend/.prettierrc`](website/frontend/.prettierrc)).
- **Règles clés :**
  - Composants autonomes (*standalone*), signaux Angular (`signal`, `computed`), un composant/service par fichier, nommage Angular 20+ sans suffixe redondant pour les pages/composants (`carte-page.ts`, `dashboard-header.ts`) et suffixes explicites pour les rôles transversaux (`*.service.ts`, `*.interface.ts`, `*.const.ts`, `*.type.ts`, `*.spec.ts`) ;
  - Interdiction des nombres magiques (`@typescript-eslint/no-magic-numbers`) et typage explicite des contrats HTTP et Socket.IO dans `src/app/constants/`.

### Prévention des anti-patrons logiciels

Le développement applique systématiquement la prévention des anti-patrons répertoriés sur [SourceMaking AntiPatterns](https://sourcemaking.com/antipatterns) : séparation entre nœuds ROS 2 et bibliothèques algorithmiques pures testables hors simulateur (`FrontierExplorer`, `CliffDetector`, `Geofence`, `BatteryModel`, `EscapePlan`, `MapMerge`), séparation entre services Angular réactifs et vues, et externalisation des constantes métier et seuils dans des fichiers dédiés (`constants/` et YAML ROS 2).

---

## 7. Heuristiques d'utilisabilité de Nielsen (R.C.4)

L'interface opérateur Angular et les réponses du serveur Flask ont été conçues selon les [10 heuristiques d'utilisabilité de Jakob Nielsen](https://www.nngroup.com/articles/ten-usability-heuristics/) :

1. **Visibilité de l'état du système :** Diffusion temps réel par Socket.IO (`state_update`, `battery_update`, `robot_positions`, `map_update`, `trajectory_update`, `command_progress`) affichant l'état de chaque robot ($\ge 1\text{ Hz}$), son pourcentage de batterie, sa distance à la base, sa pose sur la carte et le badge permanent **EN DIRECT / HORS LIGNE** dans l'en-tête (`DashboardHeader`).
2. **Correspondance entre le système et le monde réel :** Terminologie métier entièrement en français compréhensible par un opérateur (« Lancer la mission », « Terminer la mission », « Retour à la base », « Identifier », « Zone de sécurité », « En exploration », « Pas prêt ») sans jamais exposer les topics ou services ROS 2 bruts (`/go2_1/cmd_vel`, `NavigateToPose`).
3. **Contrôle et liberté de l'utilisateur :** Bouton d'arrêt immédiat (« Terminer la mission ») accessible à tout moment et prioritaire sur les plans en langage naturel, annulation directe du tracé de trajectoire ou de zone de sécurité, retrait unitaire ou global des obstacles simulés et étape de confirmation explicite avant toute exécution d'une commande traduite par le LLM.
4. **Cohérence et standards :** Palette sémantique uniforme sur toutes les pages (vert = connecté/en mission, ambre/orange = retour à la base/avertissement, rouge = erreur/arrêt/alerte de sécurité), en-tête de navigation constant (`DashboardHeader`) et composants partagés (`PageShell`, badges d'état).
5. **Prévention des erreurs :** Désactivation dynamique (`[disabled]`) des boutons selon la machine à états des robots (impossible d'identifier un robot en exploration ou de lancer un robot `NOT_READY`/`OFFLINE`), validation des bornes côté client et côté serveur (seuil de batterie $0\text{–}100\,\%$, aire minimale de zone de sécurité $\ge 4\text{ m}^2$ et côtés $\ge 1,5\text{ m}$), validation atomique sur toute la flotte (`validate_only`) et confirmation modale avant suppression d'historique.
6. **Reconnaissance plutôt que rappel :** Légende permanente sur la page Cartes, repères distincts pour chaque robot et sa base, affichage visuel des 3 variantes A* avec leur longueur en mètres, préréglages rapides du seuil de batterie et exemples de commandes en langage naturel dans le champ de saisie.
7. **Flexibilité et efficacité d'utilisation :** Mise en page adaptative (*responsive*) pour ordinateur, tablette et téléphone (R.F.10), sélection rapide d'un robot ou de toute la flotte, préréglages en un clic et boîte de commandes en langage naturel (FR/EN) permettant d'enchaîner plusieurs actions ou de changer d'onglet rapidement.
8. **Design esthétique et minimaliste :** Hiérarchisation visuelle centrée sur la carte temps réel et les cartes d'état des robots ; les journaux détaillés d'événements de débogage (R.C.1) restent masqués par défaut et ne sont chargés qu'à la demande dans le panneau de détail d'une mission (`MissionDetail`).
9. **Aide à la reconnaissance, au diagnostic et à la récupération des erreurs :** Aucune trace d'exécution Python ou code interne Nav2 brut n'est renvoyé à l'opérateur ; Flask et `go2_state_manager` retournent des messages structurés en français précisant le robot concerné et la cause exacte (ex. *« Le robot est tombé »*, *« La destination est hors de la zone de sécurité »*), accompagnés de bannières d'alerte fermables (`SafetyAlert`, `TrajectoryAlert`) et d'un bouton **Réessayer** en cas de perte serveur.
10. **Aide et documentation :** Descriptions explicites sur les cartes d'accueil (`MainPage`), indications contextuelles d'utilisation pour les outils de carte (points de passage, destination A*, tracé de zone de sécurité, palette d'obstacles) et exemples intégrés dans l'interface de commande vocale/textuelle.

---

## 8. Stratégie de tests et intégration continue (R.Q.2)

Chaque couche logicielle possède sa suite de tests automatisés exécutée systématiquement dans le pipeline GitLab CI ([`.gitlab-ci.yml`](.gitlab-ci.yml)) :

| Couche | Cadriciel | Commande locale | Couverture principale |
|---|---|---|---|
| **ROS 2 (C++ / Python)** | `GTest` (`ament_cmake_gtest`) & `pytest` (`ament_cmake_pytest`) | `docker compose exec robot bash -lc "cd /home/ws && colcon build && colcon test && colcon test-result --verbose"` | Machine à états, batterie, retour base, trajectoires, identification, détection de chute, frontières, détection/couche falaise, géométrie/couche geofence, fusion de cartes, filtre de sol/scan, recouvrement `Escape`, générateur de mondes et linters `ament_*`. |
| **Backend Flask** | `pytest` (`app.test_client()`) | `cd website && docker compose run --rm backend python3 -m pytest` | Contrat REST complet, exécution et traduction des commandes NL, gestion de flotte, geofence atomique, planification des 3 chemins A*, obstacles, alertes de sécurité, journalisation/suppression et analyses de missions, événements Socket.IO et `RobotClient`. |
| **Frontend Angular** | `Vitest` (`ng test`) | `cd website && docker compose run --rm frontend npm test -- --watch=false` | Services (`RobotDataService`, `CommandService`, `GeofenceService`, `ObstacleService`, `SafetyAlertService`, `TrajectoryService`), pages (`AnalysisPage`, `MissionHistoryPage`, `DashboardHeader`) et utilitaires géométriques/graphiques. |

Les procédures reproductibles de tests manuels (locomotion Gazebo, évitement temps réel, essais physiques et multi-appareils) sont consignées dans [`Tests.pdf`](Tests.pdf).
