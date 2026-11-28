# INF3995-102 — Station au sol et autonomie pour flotte Unitree Go2

Système de contrôle, de supervision et d'exploration autonome pour une flotte de robots quadrupèdes **Unitree Go2**, composé d'une simulation **ROS 2 Jazzy / Gazebo Harmonic**, d'un backend **Flask / Socket.IO** relié via **rosbridge** et d'une interface web **Angular**.

---

## Table des matières

1. [Arborescence du dépôt](#arborescence-du-dépôt)
2. [Prérequis et installation](#prérequis-et-installation)
3. [Démarrage du système](#démarrage-du-système)
4. [Guide d'utilisation rapide](#guide-dutilisation-rapide)
5. [États des robots (R.F.3)](#états-des-robots-rf3)
6. [Seuil de retour automatique à la base (R.F.7)](#seuil-de-retour-automatique-à-la-base-rf7)
7. [Conventions de codage (R.Q.1)](#conventions-de-codage-rq1)
8. [Tests automatisés (R.Q.2)](#tests-automatisés-rq2)

---

## Arborescence du dépôt

```text
INF3995-102/
├── docker-compose.yml              # Orchestration complète (simulation robot + backend + frontend)
├── docker-compose.gpu.yml          # Surcharge GPU pour Gazebo/RViz
├── .gitlab-ci.yml                  # Pipeline CI (lint, tests, build et publication Docker)
├── CONTRIBUTING.md                 # Conventions Git (branches, Conventional Commits, MR)
├── DEMOS.md                        # Liens vers les vidéos de démonstration
├── robot/                          # Environnement ROS 2 Jazzy & simulation Gazebo Harmonic
│   ├── Dockerfile                  # Image ROS 2 Jazzy + Gazebo + dépendances
│   ├── docker-compose.yml          # Conteneur de développement robot
│   ├── docker-compose.gpu.yml      # Accès GPU (/dev/dri) pour le conteneur robot
│   ├── docker-compose.system.yml   # Lancement automatique d'exploration.launch.py
│   ├── docs/                       # Guides techniques détaillés (navigation, mapping, web-bridge, etc.)
│   └── ws/src/                     # Espace de travail colcon (packages ROS 2)
│       ├── go2_bringup/            # Fichiers de lancement (sim.launch.py, exploration.launch.py, robot.launch.py, nav.launch.py, slam.launch.py)
│       ├── go2_controller/         # Nœud node_controller : relais d'état et lancement/arrêt des algorithmes
│       ├── go2_msgs/               # Messages et services ROS 2 (RobotState, StartMission, ReturnHome, etc.)
│       ├── go2_nav/                # Configuration Nav2, slam_toolbox, filtre scan et récupération
│       ├── go2_self_exploration/   # Algorithme d'exploration par frontières (frontier_explorer)
│       ├── go2_sim_tools/          # Outils de simulation, pont d'obstacles (/spawn_obstacle) et relais d'horloge
│       ├── go2_sim_world/          # Monde Gazebo arena.sdf et générateur de mondes aléatoires
│       ├── go2_state_manager/      # Gestionnaire d'état, batterie, RTH automatique, trajectoires et identification
│       └── unitree_go2_ros2/       # Code tiers vendored (description URDF Go2 et contrôleur CHAMP)
└── website/                        # Station au sol (backend + interface web)
    ├── docker-compose.yml          # Services frontend (:8080) et backend (:5050)
    ├── LINTING.md                  # Commandes de lint Docker pour le site web
    ├── docs/api-contract.md        # Contrat d'interface HTTP, Socket.IO et ROS
    ├── backend/                    # API REST Flask + Socket.IO + client roslibpy (Python 3.12)
    │   ├── api_routes.py           # Routes HTTP (/api/robots, /api/mission/*, /api/config/*, /api/obstacles)
    │   ├── robot_client.py         # Client rosbridge (appels de services et abonnements topics)
    │   ├── socket_events.py        # Diffusion temps réel vers le navigateur
    │   ├── mission_logger.py       # Persistance TinyDB des missions, journaux et cartes
    │   ├── constants/              # Constantes, enums d'états et codes HTTP
    │   └── tests/                  # Suite de tests pytest
    └── frontend/                   # Application web Angular 22 (TypeScript, SCSS, Vitest)
        └── src/app/
            ├── pages/              # Pages : main-page, robot-stats-page, carte-page, mission-history-page
            ├── components/         # Composants réutilisables (en-tête, planificateur de trajectoire, obstacles)
            ├── services/           # Services HTTP et Socket.IO
            └── constants/          # Enums d'états, routes API et labels UI
```

---

## Prérequis et installation

### Prérequis machine

- **Docker** avec le plugin **Docker Compose** (`docker compose`)
- **Linux avec X11** (pour l'affichage des fenêtres Gazebo et RViz ; optionnel en mode headless)
- **Pilote GPU OpenGL** fonctionnel (recommandé pour Gazebo Harmonic / `ogre2`)

Aucune installation locale de ROS 2 ou de Gazebo n'est requise sur la machine hôte : tout s'exécute dans les conteneurs Docker.

### Configuration initiale (`.env`)

À la première installation, générez `robot/.env` et liez-le à la racine du dépôt afin que Docker Compose utilise votre `UID`/`GID` et le support GPU s'il est disponible :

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
ln -sf robot/.env ../.env
cd ..
```

---

## Démarrage du système

### Option A — Système complet en une commande (recommandé)

Depuis la racine du dépôt :

```bash
docker compose up
```

Cette commande construit et démarre :
1. Le conteneur **robot** (compile l'espace de travail `colcon`, lance Gazebo Harmonic, Nav2, `slam_toolbox`, `state_manager`, `node_controller` et `rosbridge` sur le port `9090` pour `go2_1` et `go2_2`).
2. Le **backend** Flask/Socket.IO sur `http://localhost:5050`.
3. L'interface web **frontend** Angular sur `http://localhost:8080`.

Variables utiles pour personnaliser le lancement :

```bash
# Un seul robot (adapter LAUNCH_ARGS et ROBOT_IDS ensemble)
LAUNCH_ARGS="num_robots:=1" ROBOT_IDS=go2_1 docker compose up

# Mode sans fenêtre Gazebo ni RViz
LAUNCH_ARGS="gui:=false rviz:=false" docker compose up -d
```

Pour arrêter l'ensemble :

```bash
docker compose down
```

### Option B — Démarrer les composants séparément

1. **Simulation / ROS 2** (depuis `robot/`) :
   ```bash
   cd robot
   docker compose up -d
   docker compose exec robot bash
   colcon build --symlink-install
   source install/setup.bash
   ros2 launch go2_bringup exploration.launch.py
   ```
2. **Backend et Frontend** (depuis `website/`) :
   ```bash
   cd website
   docker compose up --build
   ```

---

## Guide d'utilisation rapide

1. Ouvrez **http://localhost:8080** dans votre navigateur.
2. Accédez à la page **État de la flotte** (onglet *Robots*) :
   - Vérifiez que les robots affichent le statut **En ligne** (point vert). S'ils affichent **Pas prêt**, patientez quelques secondes que Nav2 termine son initialisation.
   - Cliquez sur **Identifier** sur une carte robot pour déclencher le geste d'identification (oscillation du corps de 3 s en simulation).
   - Sélectionnez un ou plusieurs robots en cliquant sur leur carte, puis cliquez sur **Lancer la mission**.
   - Pendant une mission, utilisez **Retour à la base** (global) ou **RTH** (par robot) pour rappeler les robots au point de départ, ou **Terminer la mission** pour tout arrêter immédiatement.
   - Utilisez la barre **Seuil de retour automatique à la base** en haut de la page pour consulter et modifier le pourcentage de batterie déclenchant le retour automatique (voir section dédiée ci-dessous).
3. Accédez à la page **Cartes** pour suivre la carte 2D en direct, planifier une trajectoire manuelle par points de passage, placer/supprimer des obstacles en simulation ou visualiser les objets sémantiques détectés.
4. Accédez à la page **Missions** pour consulter l'historique, trier les missions passées, inspecter les journaux d'événements et revoir la carte finale enregistrée.

---

## États des robots (R.F.3)

Les états sont définis dans [`robot/ws/src/go2_msgs/msg/RobotState.msg`](robot/ws/src/go2_msgs/msg/RobotState.msg), gérés par `go2_state_manager` et `go2_controller`, traduits en chaînes par `STATE_NAMES` dans [`website/backend/constants/robot_state.py`](website/backend/constants/robot_state.py), puis mappés vers l'interface dans [`website/frontend/src/app/constants/const/robot.const.ts`](website/frontend/src/app/constants/const/robot.const.ts).

| Code ROS (`go2_msgs`) | État Backend / Contrat | Libellé UI (`ROBOT_STATUS_LABEL`) | Couleur / Classe CSS | Signification |
|---|---|---|---|---|
| `0` (`IDLE`) | `IDLE` | **En ligne** | Vert (`status-online`) | Robot prêt et disponible, aucune mission en cours. Sélectionnable pour une mission ou une identification. |
| `1` (`EXPLORING`) | `EXPLORING` | **En mission** | Bleu (`status-mission`) | Exploration autonome en cours (`frontier_exploration`). |
| `2` (`RETURNING`) | `RETURNING` | **Retour à la base** | Bleu / bordure violette (`status-returning`) | Retour vers la position de départ (déclenché manuellement ou automatiquement par batterie faible). |
| `3` (`ERROR`) | `ERROR` | **Maintenance** | Ambre (`status-maintenance`) | Erreur critique : batterie épuisée (`0%`), échec du retour à la base après `max_rth_retries` (2 tentatives), perte de contrôleur ou arrêt anormal de l'algorithme. |
| `4` (`IDENTIFYING`) | `IDENTIFYING` | **En identification** | Rose (`status-identifying`) | Exécution du geste d'identification physique (3 s en simulation). |
| `5` (`STARTING`) | `STARTING` | **Démarrage de la mission** | Violet (`status-starting`) | Requête `start_mission` acceptée ; attente de la confirmation de démarrage de l'algorithme. |
| `6` (`NOT_READY`) | `NOT_READY` | **Pas prêt** | Jaune (`status-not-ready`) | Nœud connecté mais Nav2 ou l'odométrie n'est pas encore actif. Non sélectionnable. |
| `7` (`NAVIGATING`) | `NAVIGATING` | **Trajectoire manuelle** | Bleu (`status-trajectory`) | Suivi d'une trajectoire manuelle définie par points de passage (`follow_trajectory`). |
| — *(synthétique backend)* | `OFFLINE` | **Hors ligne** | Rouge (`status-offline`) | Aucun message `robot_state` reçu au démarrage ou silence supérieur à `OFFLINE_TIMEOUT_SEC` (`3.0 s`). |

> **Note :** L'enum frontend `RobotStatus` contient également une valeur interne `Error` (`'error'` / `'Erreur'`), mais le mapping `STATUS_FOR_STATE` associe `ContractState.Error` à `RobotStatus.Maintenance` (**Maintenance**).

### Transitions principales

- `NOT_READY` → `IDLE` : dès que l'odométrie est reçue et que le serveur d'action Nav2 `navigate_to_pose` est actif.
- `IDLE` → `IDENTIFYING` → `IDLE` : sur appel au service `/{robot_id}/identify` (dure `identify_duration = 3.0 s`, interrompable par `stop_mission`).
- `IDLE` → `STARTING` → `EXPLORING` : sur appel à `start_mission` lorsque `battery_percent > low_battery_threshold` et Nav2 est prêt (revient à `IDLE` si le démarrage est refusé).
- `IDLE` → `NAVIGATING` → `IDLE` : sur appel à `follow_trajectory` jusqu'à complétion, annulation ou blocage.
- `EXPLORING` / `NAVIGATING` / `IDLE` → `RETURNING` :
  - **Automatique (R.F.7)** : depuis `EXPLORING` ou `NAVIGATING` dès que `battery_percent <= low_battery_threshold` (`30.0 %` par défaut).
  - **Manuel (R.F.6)** : sur appel à `/{robot_id}/return_home`.
- `RETURNING` → `IDLE` : lorsque la distance au point de départ est inférieure ou égale à `home_tolerance` (`1.0 m` par défaut) ou à la réussite du but Nav2.
- `RETURNING` → `ERROR` : après `max_rth_retries` (`2`) échecs de navigation Nav2.
- `*` → `ERROR` : lorsque `battery_percent <= 0.0` (batterie épuisée : arrêt immédiat des moteurs) ou arrêt inattendu de l'algorithme.
- `*` → `OFFLINE` : côté backend après `3.0 s` sans battement de cœur sur `/{robot_id}/robot_state` ; revient à l'état rapporté dès qu'un nouveau message arrive.

---

## Seuil de retour automatique à la base (R.F.7)

- **Affichage** : Sur la page **État de la flotte** (`RobotStatsPage`), la barre *Seuil de retour automatique à la base* affiche le seuil actif (par défaut **30%**). Chaque carte robot affiche également un repère visuel ambre directement sur sa barre de batterie.
- **Configuration depuis l'UI** : Saisissez une valeur entre `0` et `100` (%) dans le champ **Nouveau seuil (%)** puis cliquez sur **Appliquer**.
  - L'interface valide la saisie (`0 <= seuil <= 100`) et envoie `PUT /api/config/battery-threshold` (`{ "threshold": <valeur> }`) au backend.
  - Le backend met à jour sa valeur de référence (`GET /api/config/battery-threshold`) et propage immédiatement le paramètre `low_battery_threshold` à chaque robot via le service ROS 2 `/{robot_id}/state_manager/set_parameters` (`rcl_interfaces/srv/SetParameters`, autorisé dans `services_glob` de `rosbridge`).
  - Dès que `battery_percent <= low_battery_threshold` pendant `EXPLORING` ou `NAVIGATING`, `state_manager_node` annule la mission en cours et passe en `RETURNING`. De plus, `start_mission` et `follow_trajectory` refusent de démarrer si la batterie est déjà au seuil ou en dessous.

---

## Conventions de codage (R.Q.1)

Le projet applique exclusivement des guides de style officiels reconnus (aucune convention maison) et suit activement les recommandations anti-patrons de [SourceMaking](https://sourcemaking.com/antipatterns) :

| Couche | Guides de style officiels | Outils de vérification |
|---|---|---|
| **ROS 2 — C++** (`robot/ws/src/`) | [ROS 2 C++ Style Guide](https://docs.ros.org/en/rolling/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html) (basé sur le Google C++ Style Guide) | `ament_cpplint`, `ament_uncrustify`, `ament_lint_cmake`, `ament_xmllint` |
| **ROS 2 & Backend Flask — Python** (`website/backend/`, `robot/ws/src/`) | [PEP 8](https://peps.python.org/pep-0008/) + [Google Python Style Guide](https://google.github.io/styleguide/pyguide.html) (docstrings & typage PEP 484) | `ruff`, `ament_flake8`, `ament_pep257` |
| **Frontend — Angular / TypeScript** (`website/frontend/`) | [Angular Style Guide](https://angular.dev/style-guide) + [Google TypeScript Style Guide](https://google.github.io/styleguide/tsguide.html) | `eslint`, `prettier`, `tsc --strict` |

### C++ — Packages ROS 2 (`robot/ws/src/`)

Le projet suit le [**ROS 2 C++ Style Guide**](https://docs.ros.org/en/rolling/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html) afin d'être aligné avec `ament_uncrustify` et `ament_cpplint` :

| Élément | Convention | Exemple |
|---|---|---|
| Fichiers | `snake_case` (`.hpp` / `.cpp`) | `state_manager_node.cpp` |
| Classes, structs, enums | `PascalCase` | `StateManager`, `FrontierExplorer` |
| Fonctions et méthodes | `snake_case` | `return_home()`, `compute_next_goal()` |
| Variables locales | `snake_case` | `current_pose` |
| Attributs membres | `snake_case_` (suffixe `_`) | `low_battery_threshold_` |
| Constantes et macros | `UPPER_SNAKE_CASE` | `DEFAULT_BEHAVIOR` |
| Namespaces, packages, topics, services | `snake_case` | `go2_state_manager` |

- **Formatage** : 2 espaces d'indentation (pas de tabulations), 100 colonnes maximum, accolade ouvrante de fonction/classe/enum sur sa propre ligne, aucun `using namespace std;` dans les en-têtes.
- **Exception documentée** : utilisation uniforme de `#pragma once` pour les gardes d'en-tête dans les packages internes au lieu des macros `#ifndef` (voir `robot/docs/development.md`).
- **Vérification** (dans le conteneur ROS 2, depuis `/home/ws/src`) :
  ```bash
  ament_uncrustify <package>
  ament_cpplint <package>
  ament_lint_cmake <package>
  ament_xmllint <package>
  ```
  *(Note : `ament_uncrustify --reformat <package>` corrige automatiquement le formatage.)*

### Python — Backend (`website/backend/`) et scripts ROS (`robot/ws/src/`)

Le projet suit [**PEP 8**](https://peps.python.org/pep-0008/) et le [**Google Python Style Guide**](https://google.github.io/styleguide/pyguide.html) (annotations de type statiques PEP 484 et docstrings au format Google) :

- **Nommage (PEP 8)** : fichiers, fonctions et variables en `snake_case`, classes et `StrEnum` en `PascalCase`, constantes globales en `UPPER_SNAKE_CASE`.
- **Backend (`website/backend/pyproject.toml`)** : Python 3.12, linter **Ruff** (`select = ["E4", "E7", "E9", "F", "C90", "E501"]`, longueur max `120` caractères, complexité McCabe max `10`).
  - Vérification :
    ```bash
    cd website/backend && python3 -m ruff check .
    # ou via Docker depuis website/ :
    docker compose run --rm backend python3 -m ruff check
    ```
- **ROS 2 Python / launch files (`robot/ws/src/ament_flake8.ini`)** : `ament_flake8` (`max-line-length = 99`, `import-order-style = google`) et `ament_pep257`.
  - **Exceptions documentées** : règle `Q000` ignorée dans `ament_flake8.ini` (guillemets doubles conservés pour cohérence avec Ruff/Black) et règle `D213` ignorée dans `ament_pep257` (première ligne de docstring sur la ligne d'ouverture `"""`, conforme au style Google).
  - Vérification (dans le conteneur ROS 2, depuis `/home/ws/src`) :
    ```bash
    ament_flake8 <package> --config ament_flake8.ini
    ament_pep257 <package> --add-ignore D213
    ```

### TypeScript / Angular / HTML / SCSS (`website/frontend/`)

Le projet suit l'[**Angular Style Guide**](https://angular.dev/style-guide) (Angular 22) et le [**Google TypeScript Style Guide**](https://google.github.io/styleguide/tsguide.html) :

- **Nommage** : fichiers `kebab-case`, classes/interfaces/types/enums et membres d'enum en `PascalCase` (`RobotStatsPage`, `RobotStatus.NotReady`), variables et méthodes en `camelCase`, constantes en `camelCase` ou `UPPER_CASE`.
- **Convention Angular 20+ documentée** : les composants suivent la recommandation officielle Angular 20+ sans suffixe `.component` (`robot-stats-page.ts`, `dashboard-header.ts`), tandis que les autres artefacts conservent leur suffixe explicite (`.service.ts`, `.interface.ts`, `.const.ts`, `.type.ts`, `.spec.ts`). Un seul composant ou service par fichier (`max-classes-per-file: 1`).
- **Formatage et règles** (`tsconfig.json`, `.editorconfig`, `.prettierrc`, `eslint.config.js`) :
  - Mode strict TypeScript (`strict: true`) et templates Angular stricts (`strictTemplates: true`).
  - Indentation de 2 espaces, guillemets simples (`'`), point-virgule obligatoire (`;`), virgules finales multilignes.
  - Prettier : `printWidth: 100`, `singleQuote: true`, parser `angular` pour `.html`.
  - ESLint (`--max-warnings=0`) : `max-len: 150`, `max-lines: 500`, `complexity: 15`, `max-classes-per-file: 1`, `no-console`, `no-explicit-any`, `no-magic-numbers`, imports relatifs `../*` interdits (utiliser `@app/` et `@environments/`).
- **Vérification** :
  ```bash
  cd website/frontend && npm run lint && npm run format:check
  # Formatage automatique :
  cd website/frontend && npm run format
  # ou via Docker depuis website/ :
  docker compose run --rm frontend npm run lint
  ```

### Prévention des anti-patrons ([SourceMaking](https://sourcemaking.com/antipatterns))

- **ROS 2** : externaliser les seuils dans des paramètres ROS / fichiers YAML (éviter les *Magic Numbers*), supprimer le code mort (*Lava Flow*) et vérifier les pointeurs/verrous avant déréférencement.
- **Flask** : séparer les routes HTTP de la logique métier et des utilitaires partagés (éviter le *Spaghetti Code* et le *Copy and Paste Programming*), protéger l'état partagé par verrous.
- **Angular** : isoler les appels HTTP/Socket.IO dans des services injectables (éviter les composants monolithiques), utiliser `takeUntilDestroyed()`, typer strictement sans `any` ni `$any()`, et supprimer le code inutilisé (*Lava Flow*).

### Git et commits (`CONTRIBUTING.md`)

- **Branches** : `feature/<desc>`, `bugfix/<desc>`, `hotfix/<desc>`, `doc/<desc>` (minuscules, sans accent).
- **Commits** : Conventional Commits (`feat`, `fix`, `docs`, `style`, `refactor`, `test`, `chore`).

---

## Tests automatisés (R.Q.2)

### 1. Backend Python (`website/backend/`)

Tests unitaires avec **pytest** (utilisant un store TinyDB en mémoire dans `tests/conftest.py`, sans besoin de rosbridge actif) :

```bash
cd website/backend
python3 -m compileall -q .
python3 -m pytest
```

*Via Docker (Python 3.12, depuis `website/`) :*

```bash
docker compose run --rm backend python3 -m pytest
```

**Interprétation** : Un code de sortie `0` et le résumé `X passed` confirment que les routes API, les événements Socket.IO, le client rosbridge et le journal de missions respectent le contrat.

### 2. Frontend Angular (`website/frontend/`)

Tests unitaires avec **Vitest** via Angular CLI (requiert Node.js `>= 22.22.3` / `24.x` / `26.x`) :

```bash
cd website/frontend
npm test -- --watch=false --no-progress
npm run build -- --configuration production
```

*Via Docker (`node:26-alpine`, depuis `website/frontend/`) :*

```bash
docker run --rm -v "$PWD":/app -w /app node:26-alpine npm test -- --watch=false --no-progress
```

**Interprétation** : Tous les fichiers `*.spec.ts` doivent passer (`Test Files X passed`, code de sortie `0`).

### 3. Robot / Simulation ROS 2 (`robot/ws/`)

Les tests C++ (**GTest**), Python (**pytest**) et les linters **ament** s'exécutent dans le conteneur ROS 2 Jazzy :

```bash
cd robot
docker compose exec robot bash
cd /home/ws
colcon build --symlink-install
source install/setup.bash
colcon test --executor sequential --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
```

Pour tester un seul package (ex. `go2_state_manager` ou `go2_self_exploration`) :

```bash
colcon build --packages-select go2_state_manager
colcon test --packages-select go2_state_manager --event-handlers console_direct+
colcon test-result --verbose
```

**Interprétation** : `colcon test-result --verbose` doit se terminer par `0 errors, 0 failures`. Comme `colcon test` exécute aussi les linters `ament`, un échec peut provenir soit d'un test unitaire, soit d'une règle de lint signalée dans la sortie détaillée.
