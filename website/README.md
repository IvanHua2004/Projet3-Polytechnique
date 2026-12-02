# Station au sol Web (`website/`)

Application Web de supervision, de planification, de patrouille et d'analyse pour la flotte de robots quadrupèdes Unitree Go2 (**Équipe 102 — Homble**).

Elle réunit trois services orchestrés par Docker Compose :

| Service | Technologie | Port | Rôle |
|---|---|---|---|
| `frontend` | Angular 22 + TypeScript 6 + Nginx | `8080` (`0.0.0.0:8080`) | Interface opérateur responsive (ordinateur, tablette, téléphone — R.F.10) |
| `backend` | Python 3.12 + Flask + Flask-SocketIO + `roslibpy` + TinyDB + Pillow | `5050` | API REST `/api/*`, diffusion temps réel Socket.IO, client `rosbridge` (+ `heartbeat` 1 Hz), planificateur A* (`path_planner.py`), exports de cartes, clichés de patrouille et persistance |
| `ollama` | `ollama/ollama` (`qwen2.5:3b`) | `127.0.0.1:11434` | Traduction locale hors ligne des commandes en langage naturel FR/EN (R.F.21) |

---

## Démarrage

### Avec la simulation complète (recommandé)

Depuis la racine du dépôt :

```bash
docker compose up
```

### Station au sol seule

Lorsque `rosbridge` tourne déjà ailleurs (conteneur `robot` séparé ou robot physique sur le réseau) :

```bash
cd website
docker compose up
```

Ouvrez ensuite <http://localhost:8080> (ou `http://<ip-de-la-station>:8080` depuis un autre appareil du réseau local).

> **Premier démarrage d'Ollama :** le conteneur `ollama` télécharge une seule fois le modèle `qwen2.5:3b` (~1,9 Go) dans le volume persistant `ollama` avant que `backend` ne démarre. Sur une machine dotée d'un GPU NVIDIA et de `nvidia-ctk`, incluez `docker-compose.nvidia.yml` (géré automatiquement par le script `.env` à la racine) pour réduire la latence de génération d'environ une minute sur CPU à quelques secondes sur GPU.

### Variables d'environnement principales (`backend`)

| Variable | Défaut | Description |
|---|---|---|
| `ROBOT_IDS` | `go2_1,go2_2` | Liste séparée par des virgules des identifiants de robots gérés |
| `ROSBRIDGE_HOST` | passerelle hôte Docker (`host.docker.internal`) | Adresse IP ou nom d'hôte du serveur `rosbridge` |
| `ROSBRIDGE_PORT` | `9090` | Port WebSocket de `rosbridge` |
| `OLLAMA_URL` | `http://ollama:11434` | URL du service Ollama |
| `OLLAMA_MODEL` | `qwen2.5:3b` | Modèle de langage local utilisé pour R.F.21 |
| `PATROL_CONFIG_PATH` | `config/patrol.json` | Fichier de points de contrôle prédéfinis pour la patrouille (R.F.29) |

---

## Organisation du dossier

```text
website/
├── docker-compose.yml            # Services frontend, backend et ollama
├── docker-compose.nvidia.yml     # Surcharge GPU NVIDIA pour ollama
├── LINTING.md                    # Commandes ESLint, Prettier et Ruff
├── backend/                      # Serveur Flask + Socket.IO
│   ├── main.py                   # Point d'entrée Flask-SocketIO, connexion rosbridge et tâches de fond
│   ├── api_routes.py             # Routes REST /api/* typées (missions, cartes, patrouille, geofence, NL…)
│   ├── socket_events.py          # Diffusion temps réel Socket.IO, surveillance OFFLINE et heartbeat 1 Hz
│   ├── robot_client.py           # Client roslibpy (services, topics ROS 2 et fusion d'objets sémantiques)
│   ├── fleet.py                  # Coordination multi-robots (RTH de flotte, geofence)
│   ├── path_planner.py           # Génération de 3 trajectoires candidates A* distinctes (R.F.14)
│   ├── patrol_snapshots.py       # Encodage et persistance disque des clichés JPEG de patrouille (R.F.29)
│   ├── geofence.py               # Persistance et verrou de la zone de sécurité (R.F.19)
│   ├── mission_logger.py         # Journalisation TinyDB des missions, télémétrie, cartes et objets
│   ├── mission_analysis.py       # Calculs comparatifs inter-missions (R.F.16)
│   ├── alert_logger.py           # Journalisation TinyDB des alertes de sécurité
│   ├── map_image.py              # Rendu PNG/JPG/PGM/YAML des grilles d'occupation et annotations
│   ├── nl_translator.py          # Traduction d'instructions FR/EN via Ollama (R.F.21)
│   ├── command_executor.py       # Exécution séquentielle annulable des plans d'actions
│   ├── schemas.py                # Validation Pydantic stricte des requêtes
│   ├── config/patrol.json        # Points de contrôle de patrouille par défaut
│   ├── constants/                # Constantes et énumérations métier
│   └── tests/                    # 18 fichiers de tests unitaires et d'intégration pytest
├── frontend/                     # Application opérateur Angular 22 (voir frontend/README.md)
└── docs/
    ├── api-contract.md           # Spécification complète HTTP, Socket.IO et rosbridge
    └── architecture/             # Diagrammes Mermaid (.mmd) de la station au sol
```

---

## Tests et qualité du code

Depuis le dossier `website/` :

```bash
# Linters et formatage (R.Q.1)
docker compose run --rm frontend npm run lint
docker compose run --rm frontend npm run format:check
docker compose run --rm backend python3 -m ruff check .

# Tests automatisés (R.Q.2)
docker compose run --rm frontend npm test -- --watch=false
docker compose run --rm backend python3 -m pytest
```

Voir également :
- [`LINTING.md`](LINTING.md) — détails sur les vérifications statiques et le formatage ;
- [`frontend/README.md`](frontend/README.md) — architecture et commandes de développement Angular ;
- [`docs/api-contract.md`](docs/api-contract.md) — contrat complet REST, Socket.IO et ROS 2 `rosbridge`.
