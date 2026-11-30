# Directives de Contribution

Ce document définit les règles de gestion de versions, de nommage des commits, de demandes de fusion (*Merge Requests*) et de revue de code pour le projet **INF3995-102**. Pour les conventions de style par langage (C++, Python, TypeScript/Angular — R.Q.1), consultez le [`README.md`](README.md#6-conventions-de-codage-et-qualité-logicielle-rq1).

## 1. Gestion des Branches

* **Branches principales :**
  * `master` ou `main` : Code stable (production / évaluation).
  * `dev` : Intégration continue des nouvelles fonctionnalités.

* **Format de nommage :** `type/description-courte` (ou `type/<numero-issue>-description-courte`)
  * **Types :** `feature/`, `bugfix/` (ou `fix/`), `hotfix/`, `doc/`

* **Règles de nommage :**
  * Minuscules et chiffres uniquement (**aucun accent**).
  * Utiliser un séparateur cohérent (`-` dans la description, `/` après le type).
  * Langue cohérente (français ou anglais).

* **Structure :**
  * Décomposer les fonctionnalités volumineuses en sous-branches ciblées.
  * Maximum 2 à 3 niveaux de profondeur dans la hiérarchie.

* **Synchronisation :** Toujours effectuer un `git pull` de la branche cible (`dev`) et **résoudre les conflits localement** avant de pousser (`git push`).

---

## 2. Messages de Commit (Conventional Commits)

* **Format :** `<type>(portée optionnelle): <description>`
* **Types valides :**
  * `feat` : Nouvelle fonctionnalité
  * `fix` : Correction de bogue
  * `docs` : Documentation (`.md`, `.mmd`, commentaires d'architecture)
  * `style` : Formatage (espaces, Prettier, Uncrustify, Ruff) sans changement fonctionnel
  * `refactor` : Refactorisation sans ajout de fonctionnalité ni correction de bogue
  * `test` : Ajout ou mise à jour de tests automatisés (`gtest`, `pytest`, `vitest`) ou manuels
  * `chore` : Maintenance (Docker, CI/CD, dépendances)

* **Exemples adaptés au projet :**
  * `feat(nlp): traduire les commandes en langage naturel via Ollama`
  * `fix(rth): annuler le but d'exploration avant d'envoyer le retour à la base`
  * `docs(readme): documenter les conventions R.Q.1 et heuristiques R.C.4`
  * `style(frontend): formater les composants selon Prettier et ESLint`
  * `refactor(backend): extraire la planification des 3 chemins A* dans path_planner`
  * `test(state-manager): couvrir le déclenchement RTH sur seuil de batterie`
  * `chore(docker): activer le GPU NVIDIA pour Ollama uniquement s'il est détecté`

* **Règles :**
  * Si un corps de message est nécessaire, le séparer du titre par une ligne vide.
  * Expliquer le **« quoi »** et le **« pourquoi »**, pas le « comment ».

---

## 3. Demandes de Fusion (Merge Requests / MR)

* **Prérequis à la création :**
  1. Branche locale synchronisée avec la branche cible (`dev`).
  2. Conflits résolus en local.
  3. Code fonctionnel et vérifié (tests unitaires, linters ESLint / Ruff / `colcon test` et exécution réussis).

* **Contenu de la MR :**
  * **Titre :** Doit suivre la nomenclature des *Conventional Commits*.
  * **Description :** But, liste des changements principaux, impacts potentiels, statut (`Stable` / `Draft`).
  * **Assignation :** Assigner au moins un réviseur autre que soi-même.

* **Règles de taille :** Idéalement moins de 400 lignes modifiées par MR.
* **Critères de fusion :**
  1. Au moins **deux (2) approbations** d'autres membres de l'équipe.
  2. Tous les fils de discussion et commentaires sont résolus.
  3. Pipeline GitLab CI (`quality`, `verify`) réussi.

### Exemple de MR

#### **Titre de la MR :** `feat(geofence): ajouter la zone de sécurité rectangulaire sur la flotte`

#### **Description :**
##### **But**
Permettre à l'opérateur de tracer une zone de sécurité rectangulaire sur la carte et contraindre la navigation de tous les robots à l'intérieur (R.F.19).

##### **Changements principaux**
- Création du panneau `GeofencePanel` et du service `GeofenceService` côté Angular
- Ajout des routes `GET/PUT/DELETE /api/geofence` avec validation atomique sur la flotte côté Flask
- Ajout du service `SetGeofence` dans `go2_state_manager` et du greffon `GeofenceLayer` dans `go2_nav`
- Ajout des tests unitaires `pytest`, `Vitest` et `GTest`

##### **Impact potentiel**
Les costmaps locale et globale chargent désormais `go2_nav::GeofenceLayer` avant `InflationLayer` ; un retour à la base retire automatiquement la zone active.

##### **Tickets liés**
Ferme l'issue #42

---

## 4. Revue de Code

* **Critères d'évaluation :** Conformité fonctionnelle au requis, lisibilité, respect des guides de style R.Q.1, absence d'anti-patrons SourceMaking, couverture de tests R.Q.2 et respect des heuristiques de Nielsen R.C.4 pour l'interface Web.
* **Validation locale requise :** Le réviseur **doit** récupérer la branche en local pour compiler, lancer les tests, tester manuellement le comportement et s'assurer de l'absence de régression.
* **Commentaires :** Rester constructif, justifier techniquement les changements demandés et poser des questions si une intention d'architecture manque de clarté.
