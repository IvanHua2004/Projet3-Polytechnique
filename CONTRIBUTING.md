# Directives de Contribution

## 1. Gestion des Branches

* **Branches principales :**
* `master` ou `main` : Code stable (production/évaluation).
* `dev` : Intégration des nouvelles fonctionnalités.


* **Format de nommage :** `type/description-courte`
* **Types :** `feature/`, `bugfix/`, `hotfix/`, `doc/`


* **Règles de nommage :**
* Minuscules et chiffres uniquement (**aucun accent**).
* Utiliser un séparateur unique (`-` ou `/`).
* Langue cohérente (français ou anglais).


* **Structure :**
* Décomposer les grosses fonctionnalités en sous-branches.
* Maximum 2 à 3 niveaux de profondeur dans la hiérarchie.


* **Synchronisation :** Toujours faire un `git pull` de la branche cible et **résoudre les conflits localement** avant de pousser (`git push`).

## 2. Messages de Commit (Conventional Commits)

* **Format :** `<type>(portée optionnelle): <description>`
* **Types valides :**
* `feat` : Nouvelle fonctionnalité
* `fix` : Correction de bug
* `docs` : Documentation
* `style` : Formatage (espaces, etc.)
* `refactor` : Refactorisation sans ajout de fonctionnalité
* `test` : Ajout/modification de tests
* `chore` : Maintenance (dépendances, etc.)

* **Exemples :**
* feat(auth): ajouter la connexion avec jeton JWT
* fix(ui): corriger le chevauchement du menu de navigation sur mobile
* docs(readme): ajouter les instructions pour l'installation locale
* style(linter): formater les fichiers selon la configuration Prettier
* refactor(api): extraire la logique de validation dans un service dédié
* chore(deps): mettre à jour la bibliothèque React vers la version 18


* **Règles :**
* Si un corps de message est nécessaire, le séparer du titre par une ligne vide.
* Expliquer le "quoi" et le "pourquoi", pas le "comment".



## 3. Demandes de Fusion (Merge Requests / MR)

* **Prérequis à la création :**
1. Branche locale mise à jour avec la branche cible.
2. Conflits résolus en local.
3. Code fonctionnel (tests, lint, exécution réussis).


* **Contenu de la MR :**
* **Titre :** Doit suivre la nomenclature des Conventional Commits.
* **Description :** But, liste des changements, impacts potentiels, statut (Stable/Draft).
* **Assignation :** Assigner au moins un réviseur autre que soi-même.

* **Règles de taille :** Idéalement moins de 400 lignes modifiées.
* **Critères de fusion :**
1. Au moins deux (2) approbation d'un autre membre.
2. Tous les commentaires sont résolus.
3. Pipeline CI/tests réussi.


### **Exemple :**

#### **Titre de la MR :** feat(auth): ajouter le système de connexion utilisateur

#### **Description :**
##### **But**
Mettre en place la page de connexion et relier le formulaire à l'API d'authentification.

##### **Changements principaux**
- Création du composant `LoginComponent`
- Ajout de la route POST `/api/login` côté backend
- Intégration de la gestion des jetons (JWT) dans le stockage local
- Ajout de tests unitaires pour la validation du formulaire

##### **Impact potentiel**
Le middleware d'authentification a été modifié, vérifier que les routes protégées existantes fonctionnent toujours.

##### **Tickets liés**
Ferme l'issue #42



## 4. Revue de Code

* **Critères d'évaluation :** Fonctionnalité, lisibilité, style, tests, et justification technique (si code partiel).
* **Validation locale requise :** Le réviseur **doit** récupérer la branche en local pour compiler, tester manuellement, vérifier les performances et s'assurer qu'il n'y a pas de régression.
* **Commentaires :** Rester constructif, justifier les changements demandés et demander des clarifications si le code manque de clarté.