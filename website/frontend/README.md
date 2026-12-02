# Frontend — Interface Opérateur Angular (`website/frontend`)

Application Web autonome (*standalone*) développée avec **Angular 22**, **TypeScript 6**, **RxJS** et **Socket.IO Client**, servie en production par **Nginx** sur le port `8080`.

---

## Architecture de l'application (`src/app/`)

### Pages (`src/app/pages/`)

| Route | Composant | Responsabilité |
|---|---|---|
| `/` | `MainPage` | Page d'accueil et navigation rapide vers les vues opérationnelles |
| `/robot-stats` | `RobotStatsPage` | Contrôle de la flotte (sélection des robots, lancement/arrêt de mission, retour à la base, identification R.F.1), état/batterie/pente temps réel (R.F.3, R.F.28) et configuration du seuil de batterie (R.F.7) |
| `/cartes` | `CartePage` | Carte d'occupation fusionnée en direct (R.F.8, R.F.9), marqueurs d'objets sémantiques, poses et pentes des robots, tracé de trajectoires par points de passage (R.F.13), sélection parmi 3 chemins candidats A* (R.F.14), planification de patrouilles (R.F.29), zone de sécurité rectangulaire (R.F.19) et palette d'obstacles/modèles simulés (R.F.18) |
| `/patrol` | `PatrolPage` | Suivi dédié de la patrouille en cours ou de la dernière patrouille et galerie en direct des photos prises aux points de contrôle (R.F.29) |
| `/missions` (`/history`) | `MissionHistoryPage` | Historique persistant paginé et triable (R.F.12), suppression unitaire/multiple, consultation sur demande des journaux d'événements (R.C.1), galerie de clichés de patrouille, objets sémantiques détectés, rejeu de la carte finale (R.F.17) et exportation en PNG, JPG, PGM et YAML |
| `/analysis` | `AnalysisPage` | Analyses comparatives inter-missions (R.F.16) : vitesse d'exploration ($\text{m}^2/\text{min}$) et courbes de batterie selon la distance parcourue ($\text{m}/\%$) |

### Composants réutilisables (`src/app/components/`)

- `DashboardHeader` : barre de navigation principale, statut temps réel de connexion **EN DIRECT / HORS LIGNE**, boîte de commandes en langage naturel et bannières d'alertes.
- `CommandBox` : saisie d'instructions en français ou en anglais (R.F.21), prévisualisation du plan traduit par Ollama, confirmation explicite et suivi d'exécution étape par étape.
- `TrajectoryPlanner` & `TrajectoryAlert` : planification par points de passage ou par destination (3 variantes A*) et notification d'état/blocage.
- `PatrolPlanner` & `PatrolGallery` : configuration des boucles de points de contrôle par robot (ou chargement depuis `config/patrol.json`) et affichage des clichés horodatés (R.F.29).
- `SemanticMarker` : badge et infobulle des objets d'intérêt détectés sur la carte (**Extincteur**, **Cône de signalisation**, **Boîte en carton**).
- `GeofencePanel` : activation, aperçu dimensionnel et retrait de la zone de sécurité de la flotte.
- `ObstaclePalette` : placement et suppression d'obstacles primitifs (boîte/cylindre) ou de modèles Gazebo 3D (objets d'intérêt et distracteurs).
- `MissionDetail` : panneau de détail d'une mission passée (carte enregistrée et boutons d'exportation PNG/JPG/PGM/YAML, distances par robot, objets sémantiques, galerie de patrouille et journal d'événements).
- `PageShell` : gabarit structurel commun des vues secondaires.

### Services (`src/app/services/`)

- `RobotSocketService` : connexion Socket.IO unique multiplexant `state_update`, `battery_update`, `robot_positions`, `slope_update`, `map_update`, `obstacles_update`, `semantic_objects_update`, `missions_update`, `trajectory_update`, `patrol_snapshot`, `safety_alert`, `command_progress` et `geofence_update`.
- `RobotDataService` : état réactif de la flotte (statuts, batteries, positions, distances à la base, pentes).
- `MapDataService` : image PNG décodée, cellules explorées et métadonnées métriques de la grille d'occupation.
- `TrajectoryService` : machine à états de planification, requête des 3 chemins A* (`GET /api/robots/:id/paths`) et envoi/annulation de trajectoires.
- `PatrolService` : gestion des points de contrôle par robot, démarrage/arrêt de patrouille (`/api/patrol*`) et réception temps réel des photos.
- `SemanticObjectService` : liste réactive des objets d'intérêt détectés par la flotte (`/api/semantic-objects`).
- `GeofenceService` : lecture, validation et application de la zone de sécurité (`GET/PUT/DELETE /api/geofence`).
- `ObstacleService` : gestion des obstacles et modèles dynamiques de simulation (`/api/obstacles`).
- `MissionHistoryService` : requêtes paginées et triées d'historique, URLs d'exportation de cartes, rejeu, clichés de patrouille, analyses et suppressions (`/api/missions*`).
- `SafetyAlertService` : historique initial et flux temps réel des alertes de sécurité (`/api/alerts`, `safety_alert`).
- `CommandService` : interprétation et exécution confirmée des commandes en langage naturel (`/api/command/*`).

---

## Commandes de développement

Depuis `website/frontend/` (avec Node.js $\ge 22.22.3$, ou via `docker compose run --rm frontend <commande>` depuis `website/`) :

```bash
# Installer les dépendances
npm ci

# Serveur de développement local (http://localhost:4200, proxy API/WebSocket via proxy.conf.json vers :5050)
npm start

# Compilation de production dans dist/
npm run build -- --configuration production

# Analyse statique ESLint (0 avertissement toléré)
npm run lint

# Vérification et application du formatage Prettier
npm run format:check
npm run format

# Tests unitaires automatisés (Vitest + jsdom)
npm test -- --watch=false
```

Pour les conventions de style (Angular Style Guide, Google TypeScript Style Guide — R.Q.1), la conformité aux 10 heuristiques d'utilisabilité de Nielsen (R.C.4) et la stratégie de tests (R.Q.2), consultez le [`README.md`](../../README.md) à la racine du dépôt.
