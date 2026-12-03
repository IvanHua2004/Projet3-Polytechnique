# INF3995 — Équipe 102 (Homble)

Une flotte de robots quadrupèdes **Unitree Go2** simulés qui explorent un environnement inconnu, en dressent la carte ensemble et rentrent à leur base, le tout supervisé depuis une **interface Web** accessible sur ordinateur, tablette ou téléphone.

---

## Table des matières

1. [Avant de commencer](#1-avant-de-commencer)
2. [Installation (une seule fois)](#2-installation-une-seule-fois)
3. [Lancer le système](#3-lancer-le-système)
4. [Utiliser l'interface](#4-utiliser-linterface)
5. [États des robots](#5-états-des-robots)
6. [Compiler](#6-compiler)
7. [Lancer les tests](#7-lancer-les-tests)
8. [Vidéos de démonstration](#8-vidéos-de-démonstration)
9. [Conventions de codage (R.Q.1)](#9-conventions-de-codage-rq1)
10. [Heuristiques d'utilisabilité de Nielsen (R.C.4)](#10-heuristiques-dutilisabilité-de-nielsen-rc4)
11. [Stratégie de tests (R.Q.2)](#11-stratégie-de-tests-rq2)
12. [Comment le système est organisé](#12-comment-le-système-est-organisé)

---

## 1. Avant de commencer

Il vous faut :

- un ordinateur sous **Linux** avec un bureau graphique (les fenêtres de simulation s'y ouvrent) ;
- **Docker** et **Docker Compose v2** ([guide d'installation](https://docs.docker.com/engine/install/)). Vérifiez avec `docker compose version` ;
- environ **20 Go** d'espace disque et une connexion Internet pour le premier lancement.

Rien d'autre n'est à installer : tout le reste (ROS 2, Gazebo, Node.js, Python, le modèle de langage) tourne dans Docker.

## 2. Installation (une seule fois)

Récupérez le dépôt, puis, **depuis le dossier du dépôt**, copiez-collez ce bloc tel quel dans un terminal. Il crée deux petits fichiers de configuration (`robot/.env` et `.env`) adaptés à votre ordinateur (utilisateur, carte graphique) :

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

## 3. Lancer le système

Depuis le dossier du dépôt :

```bash
docker compose up
```

Puis ouvrez **<http://localhost:8080>** dans un navigateur. Depuis un autre appareil du même réseau (tablette, téléphone), ouvrez `http://<adresse-IP-de-l-ordinateur>:8080`.

Ce qui se passe :

- la simulation démarre avec **deux robots** dans un monde généré au hasard, et la fenêtre Gazebo s'ouvre ;
- l'interface Web devient disponible ;
- **le premier lancement est long** (plusieurs dizaines de minutes selon la connexion) : Docker télécharge et compile tout, puis télécharge une seule fois le modèle de langage (environ 1,9 Go). L'interface n'apparaît qu'une fois ce modèle téléchargé. Les lancements suivants sont bien plus rapides.

Pour **arrêter**, faites `Ctrl+C` dans le terminal, puis :

```bash
docker compose down
```

Autres façons de lancer :

| Pour… | Commande |
|---|---|
| un seul robot | `LAUNCH_ARGS="num_robots:=1" ROBOT_IDS=go2_1 docker compose up` |
| ne pas ouvrir les fenêtres Gazebo et RViz | `LAUNCH_ARGS="gui:=false rviz:=false" docker compose up` |
| le monde de tunnels et de pentes du cours | `LAUNCH_ARGS="world:=/home/ws/src/go2_sim_world/worlds/tunnels.sdf world_init_x:=-8.8 world_init_y:=14.4" docker compose up` |
| relancer la simulation sur un nouveau monde | bouton **Réinitialiser la simulation** de la page **Robots** (nouvelle carte aléatoire, ou collines et dénivelé), ou `docker compose run --rm reset` |

En cas de problème au lancement, voir [`robot/docs/troubleshooting.md`](robot/docs/troubleshooting.md).

## 4. Utiliser l'interface

L'interface compte cinq pages, accessibles depuis l'en-tête :

| Page | Ce qu'on y fait |
|---|---|
| **Robots** | Voir l'état, la batterie et la position de chaque robot. **Lancer la mission** (exploration), **Terminer la mission**, **Retour à la base**, **Identifier** un robot (il se dandine 3 s), **Récupérer** un robot en erreur. Régler le **seuil de batterie** sous lequel les robots rentrent seuls (curseur ou valeurs rapides, puis **Appliquer** ; 30 % par défaut). |
| **Cartes** | Suivre la carte construite en direct et la position des robots. Tracer une zone de sécurité, envoyer un robot vers des points précis ou vers une destination (avec un choix de 3 chemins), et ajouter ou retirer des obstacles dans la simulation. |
| **Missions** | Retrouver les missions passées, les trier, revoir leur carte et leur journal d'événements, les supprimer. |
| **Analyses** | Comparer les missions terminées : vitesse d'exploration et autonomie de la batterie. |
| **Patrouille** | Choisir des points de contrôle par robot, lancer une patrouille et voir les photos prises à chaque point. |

Le champ de commande de l'en-tête accepte aussi des instructions en français ou en anglais (« lance une mission puis ramène les robots à la base ») ; l'interface montre le plan et attend votre confirmation avant de l'exécuter.

## 5. États des robots

Chaque robot est toujours dans un seul de ces états, affiché sur la page **Robots** :

| Affiché dans l'interface | État interne | Ce que ça veut dire | Ce qu'on peut faire |
|---|---|---|---|
| **Pas prêt** | `NOT_READY` | Le robot démarre : ses pattes ou sa navigation ne sont pas encore prêtes. | Attendre (moins d'une minute en général). |
| **En ligne** | `IDLE` | Le robot est prêt et attend une commande. | Lancer une mission, une patrouille, l'identifier, l'envoyer quelque part. |
| **Démarrage de la mission** | `STARTING` | La mission a été demandée ; le robot lance l'exploration. | Terminer la mission (annule le démarrage). |
| **En mission** | `EXPLORING` | Le robot explore seul et construit la carte. | Terminer la mission, le renvoyer à la base. |
| **En mission** | `NAVIGATING` | Le robot suit un trajet ou une patrouille choisis par l'opérateur. | Terminer la mission, le renvoyer à la base. |
| **En identification** | `IDENTIFYING` | Le robot se dandine 3 s pour qu'on le reconnaisse. | Attendre ; il revient à son état précédent. |
| **Retour à la base** | `RETURNING` | Le robot rentre à son point de départ (sur demande, ou parce que sa batterie est passée sous le seuil). | Attendre ; il passe à **En ligne** une fois arrivé à moins de 1 m. |
| **Maintenance** | `ERROR` | Le robot s'est arrêté sur un problème (chute, retour impossible…) ; la raison est affichée. | **Récupérer**, ou relancer la simulation s'il est tombé. |
| **Hors ligne** | `OFFLINE` | L'interface ne reçoit plus de nouvelles du robot. | Vérifier que la simulation tourne toujours. |

## 6. Compiler

**Il n'y a rien à compiler à la main** : `docker compose up` compile l'interface Web, le serveur et les robots à chaque lancement.

Si vous modifiez le code pendant que le système tourne :

| Partie modifiée | Pour la recompiler |
|---|---|
| Robots (`robot/ws/src/`) | `docker compose exec robot bash -ic "colcon build --symlink-install"`, puis relancer la simulation (bouton **Réinitialiser la simulation**) |
| Interface Web ou serveur (`website/`) | `docker compose up --build` |

Les détails (compiler un seul paquet, déboguer) sont dans [`robot/docs/development.md`](robot/docs/development.md) et [`website/README.md`](website/README.md).

## 7. Lancer les tests

Toutes les commandes se lancent **depuis le dossier du dépôt**, après l'[installation](#2-installation-une-seule-fois). La première exécution compile les images Docker et peut prendre plusieurs minutes.

**Serveur (backend)** :

```bash
docker compose run --rm --no-deps backend python3 -m pytest
```

Réussi si la dernière ligne indique `passed` sans `failed` (par exemple `397 passed, 19 skipped`).

**Interface Web (frontend)** :

```bash
docker compose run --rm --no-deps frontend npm test -- --watch=false
```

Réussi si les lignes `Test Files` et `Tests` n'indiquent que `passed`.

**Robots** (le plus long : plusieurs minutes). Arrêtez d'abord le système (`docker compose down`), car ces tests recompilent les robots :

```bash
docker compose run --rm --no-deps robot bash -c "colcon build && colcon test && colcon test-result --verbose"
```

Réussi si la dernière ligne indique `0 errors, 0 failures`. Ces tests incluent aussi la vérification du style du code (voir la section 9).

**Style du code de l'interface Web et du serveur** :

```bash
docker compose run --rm --no-deps frontend npm run lint
docker compose run --rm --no-deps backend python3 -m ruff check .
```

Réussi si aucune erreur n'est affichée.

Les tests manuels (marche dans Gazebo, évitement d'obstacles, plusieurs appareils) sont décrits dans [`Tests.pdf`](Tests.pdf).

## 8. Vidéos de démonstration

Les vidéos de l'interface et de chaque requis sont listées dans [`DEMOS.md`](DEMOS.md).

---

## 9. Conventions de codage (R.Q.1)

Chaque langage suit **une** convention reconnue, vérifiée automatiquement par des outils lancés avec les tests (section 7) et dans l'intégration continue GitLab :

| Langage | Où | Convention suivie | Vérifiée par |
|---|---|---|---|
| C++ | robots (`robot/ws/src/`) | [ROS 2 Code Style — C++](https://docs.ros.org/en/jazzy/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html#c) | `ament_cpplint`, `ament_uncrustify` |
| Python | robots et serveur (`robot/ws/src/`, `website/backend/`) | [PEP 8](https://peps.python.org/pep-0008/), et [PEP 257](https://peps.python.org/pep-0257/) pour les docstrings | `ament_flake8`, `ament_pep257`, `ruff` |
| TypeScript / Angular | interface Web (`website/frontend/`) | [Angular Style Guide](https://angular.dev/style-guide) | `eslint` (avec `angular-eslint`), `prettier` |
| Messages de commit | tout le dépôt | [Conventional Commits](https://www.conventionalcommits.org/fr/v1.0.0/) | revue des demandes de fusion ([`CONTRIBUTING.md`](CONTRIBUTING.md)) |

En résumé, pour le nommage :

- **C++** : `PascalCase` pour les classes, `snake_case` pour les fichiers, fonctions et variables, `snake_case_` pour les attributs, `#pragma once` dans les en-têtes, 100 colonnes au plus ;
- **Python** : `snake_case` pour les fichiers, fonctions et variables, `PascalCase` pour les classes, `MAJUSCULES` pour les constantes ;
- **TypeScript** : `PascalCase` pour les classes et types, `camelCase` pour les fonctions et variables, fichiers en `kebab-case` (`robot-data.service.ts`), aucun nombre magique.

Les quelques exceptions aux outils (et leur raison) sont dans [`robot/docs/development.md`](robot/docs/development.md) et [`website/LINTING.md`](website/LINTING.md). Le code évite aussi les [anti-patrons de SourceMaking](https://sourcemaking.com/antipatterns) : les calculs sont séparés des nœuds ROS 2 et des pages Web pour être testés seuls, et les seuils et constantes sont regroupés dans des fichiers dédiés.

## 10. Heuristiques d'utilisabilité de Nielsen (R.C.4)

L'interface suit les [10 heuristiques de Jakob Nielsen](https://www.nngroup.com/articles/ten-usability-heuristics/) :

1. **Visibilité de l'état du système** : l'état, la batterie, la position et la distance à la base de chaque robot sont mis à jour au moins une fois par seconde, et l'en-tête indique en permanence **EN DIRECT** ou **HORS LIGNE**.
2. **Correspondance avec le monde réel** : tout est en français, avec les mots de l'opérateur (« Lancer la mission », « Retour à la base », « Zone de sécurité »), jamais les noms techniques de ROS 2.
3. **Contrôle et liberté** : « Terminer la mission » est toujours disponible et passe avant tout ; un trajet, une zone ou un obstacle se retire en un clic ; une commande en langage naturel n'est exécutée qu'après confirmation.
4. **Cohérence** : mêmes couleurs partout (vert = en mission, orange = retour ou avertissement, rouge = erreur ou alerte), même en-tête et mêmes badges d'état sur toutes les pages.
5. **Prévention des erreurs** : les boutons impossibles sont désactivés selon l'état du robot (pas d'identification en exploration, pas de lancement d'un robot **Pas prêt**), les valeurs sont vérifiées avant l'envoi (seuil de batterie, taille de la zone de sécurité) et une suppression d'historique demande confirmation.
6. **Reconnaître plutôt que se souvenir** : légende permanente sur la carte, un repère distinct par robot et par base, longueur affichée pour chacun des 3 chemins proposés, valeurs rapides pour le seuil de batterie, exemples dans le champ de commande.
7. **Flexibilité et efficacité** : l'interface s'adapte à l'ordinateur, à la tablette et au téléphone ; on agit sur un robot ou toute la flotte en un clic, et la commande en langage naturel enchaîne plusieurs actions.
8. **Design minimaliste** : la carte et l'état des robots sont au premier plan ; les journaux détaillés d'une mission ne s'ouvrent qu'à la demande.
9. **Aider à comprendre et corriger les erreurs** : les messages d'erreur disent en français quel robot est touché et pourquoi (« Le robot est tombé », « La destination est hors de la zone de sécurité »), et un bouton **Réessayer** apparaît si le serveur ne répond plus.
10. **Aide et documentation** : chaque page d'accueil décrit son rôle, et les outils de la carte expliquent comment s'en servir.

## 11. Stratégie de tests (R.Q.2)

Chaque partie a ses tests automatisés, lancés à chaque envoi de code dans GitLab ([`.gitlab-ci.yml`](.gitlab-ci.yml)) et en local avec les commandes de la section 7 :

| Partie | Outil | Ce qui est testé |
|---|---|---|
| Robots | GTest et pytest (via `colcon test`) | machine à états, batterie, retour à la base, trajets et patrouilles, identification, détection de chute, exploration par frontières, détection des vides, zone de sécurité, fusion de cartes, générateur de mondes, et style du code |
| Serveur | pytest | toutes les routes de l'API, commandes en langage naturel, gestion de la flotte, zone de sécurité, calcul des 3 chemins, obstacles, alertes, historique et analyses des missions |
| Interface Web | Vitest | services (données des robots, commandes, zone de sécurité, obstacles, alertes, trajets), pages (analyses, historique des missions, en-tête) et calculs géométriques |

Les procédures de tests manuels sont dans [`Tests.pdf`](Tests.pdf).

## 12. Comment le système est organisé

Le système a deux grandes parties, qui communiquent par le réseau :

- **la station au sol** ([`website/`](website/README.md)) : l'interface Web (Angular, port `8080`), le serveur (Flask, port `5050`) qui relaie les commandes et garde l'historique, et un modèle de langage local (Ollama) pour les commandes en langage naturel ;
- **les robots** ([`robot/`](robot/README.md)) : la simulation Gazebo et, pour chaque robot, ROS 2 avec la cartographie, la navigation, l'exploration autonome et un gestionnaire d'états.

```text
INF3995-102/
├── README.md             # Ce fichier
├── CONTRIBUTING.md       # Branches, commits, demandes de fusion et revues
├── DEMOS.md              # Liens vers les vidéos de démonstration
├── Tests.pdf             # Procédures de tests manuels
├── docker-compose.yml    # Lancement de tout le système
├── robot/                # Simulation et logiciel des robots (ROS 2 Jazzy, Gazebo Harmonic)
│   ├── README.md         # Utilisation détaillée de la simulation et des outils d'essai
│   ├── docs/             # Guides techniques
│   └── ws/src/           # Paquets ROS 2
└── website/              # Station au sol
    ├── README.md         # Utilisation détaillée de la station au sol
    ├── backend/          # Serveur Flask
    ├── frontend/         # Interface Angular
    └── docs/             # Contrat d'API et diagrammes
```

Pour aller plus loin :

- [`robot/README.md`](robot/README.md) : utilisation détaillée de la simulation, conduite manuelle et outils d'essai ;
- [`robot/docs/development.md`](robot/docs/development.md) : paquets ROS 2, compilation, linters et tests ;
- [`robot/docs/navigation.md`](robot/docs/navigation.md), [`mapping.md`](robot/docs/mapping.md), [`multi-robot.md`](robot/docs/multi-robot.md), [`random-worlds.md`](robot/docs/random-worlds.md), [`web-bridge.md`](robot/docs/web-bridge.md), [`semantic-map.md`](robot/docs/semantic-map.md) : fonctionnement de chaque sous-système ;
- [`website/docs/api-contract.md`](website/docs/api-contract.md) : tous les échanges entre l'interface, le serveur et les robots ;
- [`architecture.mmd`](architecture.mmd), [`robot/docs/architecture/`](robot/docs/architecture/) et [`website/docs/architecture/`](website/docs/architecture/) : diagrammes d'architecture.
