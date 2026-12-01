# INF3995-102 — Flotte de deux robots Unitree Go2

Exploration autonome à deux robots Unitree Go2 (ROS 2 Jazzy, Nav2, slam_toolbox), avec un tableau de
bord web (Flask et Angular).

| Partie | Dossier | Pour commencer |
|---|---|---|
| Robots, simulation, système complet | [`robot/`](robot/) | [robot/README.md](robot/README.md) |
| Tableau de bord, backend Flask | [`website/backend/`](website/backend/) | [website/docs/api-contract.md](website/docs/api-contract.md) |
| Tableau de bord, frontend Angular | [`website/frontend/`](website/frontend/) | [website/frontend/README.md](website/frontend/README.md) |
| Branches, commits, MR, revue | — | [CONTRIBUTING.md](CONTRIBUTING.md) |

## Conventions de codage (R.Q.1)

Chaque langage suit un guide de style reconnu, sans convention maison. Les outils ci-dessous le
vérifient. La CI ([.gitlab-ci.yml](.gitlab-ci.yml)) échoue sur une erreur des linters ament, de
`ruff` ou d'`eslint`, mais ne lance pas `prettier`.

| Langage | Guide de référence | Outils |
|---|---|---|
| C++ (ROS 2) | [ROS 2 Code Style](https://docs.ros.org/en/rolling/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html), basé sur le [Google C++ Style Guide](https://google.github.io/styleguide/cppguide.html) | `ament_uncrustify`, `ament_cpplint`, `ament_lint_cmake` |
| Python (lancements ROS 2) | [PEP 8](https://peps.python.org/pep-0008/), docstrings [PEP 257](https://peps.python.org/pep-0257/) | `ament_flake8`, `ament_pep257` |
| Python (backend Flask) | [PEP 8](https://peps.python.org/pep-0008/), docstrings selon le [Google Python Style Guide](https://google.github.io/styleguide/pyguide.html) | `ruff` ([pyproject.toml](website/backend/pyproject.toml)) |
| TypeScript (Angular) | [Angular Style Guide](https://angular.dev/style-guide) et [Google TypeScript Style Guide](https://google.github.io/styleguide/tsguide.html) | `eslint` ([eslint.config.js](website/frontend/eslint.config.js)), `prettier` ([.prettierrc](website/frontend/.prettierrc)) |

Les règles principales sont les suivantes.

- **C++.**
  - Nommage :
    - fichiers, fonctions et variables en `snake_case` ;
    - types en `CamelCase` ;
    - attributs privés avec le suffixe `_`.
  - Jamais de `using namespace` dans un en-tête.
  - Le détail et les deux exceptions de lint sont dans [robot/docs/development.md](robot/docs/development.md#naming-conventions).
- **Python.**
  - Annotations de type sur les fonctions nouvelles ou modifiées.
  - Les routes Flask valident la requête et délèguent la logique aux modules (`mission_logger.py`, `schemas.py`, `robot_client.py`).
- **TypeScript.**
  - Un composant ou un service par fichier.
  - Les fichiers sont nommés selon le guide Angular actuel : `mission-history-page.ts`, `geofence.service.ts`. Depuis Angular 20, le suffixe `.component` a disparu.
  - Les appels HTTP et WebSocket passent par des services injectables.
  - Pas de `any`.

Les revues vérifient aussi l'absence des [anti-patrons de SourceMaking](https://sourcemaking.com/antipatterns) :
- *God Object* ;
- *Magic Numbers* : les seuils sont des paramètres ROS ou des constantes nommées ;
- *Spaghetti Code* dans les routes ;
- *Copy and Paste Programming* ;
- *Lava Flow* : pas de code commenté ni mort.

Pour lancer les linters :

- **Robot :** `colcon test` dans le conteneur, qui lance aussi les tests unitaires. Voir [robot/docs/development.md](robot/docs/development.md#running-the-linters-and-the-tests).
- **Site :** voir [website/LINTING.md](website/LINTING.md) (`npm run lint`, `ruff check`), et `npx prettier --check "src/**/*.{ts,html,scss}"` dans `website/frontend`.
