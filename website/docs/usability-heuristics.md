# Heuristiques d’utilisabilité de Nielsen — Interface Web

Ce document décrit comment l’interface de la station au sol (`website/frontend`) répond aux [10 heuristiques d’utilisabilité de Jakob Nielsen](https://www.nngroup.com/articles/ten-usability-heuristics/).

---

## 1. Visibilité de l’état du système (*Visibility of system status*)
- **Flotte et robots** (`robot-stats-page`) : barre de synthèse en haut de page avec compteurs en temps réel par état (*Pas prêts*, *En ligne*, *En mission*, *Retour à la base*, *Maintenance*, *Hors ligne*) et cartes par robot affichant batterie, position, orientation, distance à la base et mission.
- **Seuil de batterie RTH** (`robot-stats-page`) : pastille permanente *Actif : X%*, pastille *Non enregistré* dès qu’une modification est en cours, état *Envoi…* pendant l’appel HTTP, puis pastille *Enregistré* une fois appliqué, en plus du repère visuel sur la jauge de batterie de chaque carte.
- **Carte, trajectoire et zone de sécurité** (`carte-page`, `geofence-panel`, `trajectory-planner`) : retour immédiat de la zone active, du tracé en cours et de l’état d’exécution de la trajectoire.

## 2. Correspondance entre le système et le monde réel (*Match between system and the real world*)
- Vocabulaire métier clair en français orienté opérateur (*En mission*, *Retour à la base*, *Zone de sécurité*, *Seuil de retour automatique (batterie)*) plutôt que des codes numériques bruts (`RobotState` 0..7).
- Unités explicites partout (`%`, `m`, `m²`, `°`) et texte explicatif sous le titre du seuil (*« Sous ce niveau, chaque robot en mission ou hors base rentre automatiquement. »*).

## 3. Contrôle et liberté de l’utilisateur (*User control and freedom*)
- **Seuil de batterie** : bouton *Annuler* (ou touche `Échap`) pour abandonner une modification non enregistrée et revenir à la valeur active, et bouton *Défaut (30%)* pour restaurer rapidement la valeur nominale.
- **Missions & RTH** : boutons distincts *Lancer la mission*, *Terminer la mission* et *Retour à la base* (global ou par robot), ainsi que la suppression/annulation de zone de sécurité ou de trajectoire.

## 4. Cohérence et standards (*Consistency and standards*)
- Navigation uniforme via `dashboard-header`, mise en page via `page-shell`, cartes et boutons harmonisés (couleurs sémantiques : vert = actif/enregistré, ambre = attention/action RTH/seuil, rouge = erreur, gris = inactif/désactivé).
- Raccourcis clavier standards respectés (`Entrée` pour valider, `Échap` pour annuler, `Tab`/`Espace` pour la sélection accessible des cartes).

## 5. Prévention des erreurs (*Error prevention*)
- **Seuil de batterie** : bornage automatique entre `0` et `100%`, bouton *Appliquer* désactivé si aucune modification n’a été faite ou pendant l’envoi, et avertissement préventif avant application si le seuil est très bas (`< 15%`) ou si au moins un robot actif se trouve déjà sous le nouveau seuil.
- **Sélection et actions** : boutons *Lancer la mission*, *RTH*, *Identifier* et *Appliquer* (zone de sécurité) désactivés avec explication lorsqu’une précondition n’est pas remplie (ex. robot hors ligne, trop proche de la base pour RTH, zone trop petite).

## 6. Reconnaissance plutôt que rappel (*Recognition rather than recall*)
- Préréglages visibles en un clic (`20%`, `30% défaut`, `50%`) pour éviter à l’opérateur de deviner une valeur sûre.
- Affichage permanent du seuil actif (`Actif : X%`), des noms des robots sélectionnés, des étiquettes d’état et des repères sur les jauges de batterie.

## 7. Flexibilité et efficacité d’utilisation (*Flexibility and efficiency of use*)
- Le seuil de batterie est modifiable de trois façons complémentaires selon le contexte : clics rapides sur les préréglages (`20%`, `30%`, `50%`), glissière continue pour ajuster visuellement, ou saisie numérique directe avec validation par `Entrée`.
- Actions disponibles aussi bien au niveau de la flotte complète que par robot individuel.

## 8. Design esthétique et minimaliste (*Aesthetic and minimalist design*)
- Présentation structurée en blocs aérés (bandeau de synthèse, carte du seuil RTH à 2 lignes claires, grille de cartes robots, barre d’action mission en bas de page).
- Les contrôles secondaires (*Annuler*, *Défaut (30%)*) et les messages d’avertissement ou d’erreur n’apparaissent que lorsqu’ils sont pertinents.

## 9. Aider les utilisateurs à reconnaître, diagnostiquer et corriger les erreurs (*Help users recognize, diagnose, and recover from errors*)
- Messages d’erreur explicites (`role="alert"`) en français indiquant la cause retournée par le serveur ou les robots (ex. *« Impossible d’appliquer le seuil : … »*, *« Identification impossible : … »*, *« Le serveur ne répond pas »*).
- En cas d’échec réseau ou de refus d’un robot, la valeur saisie par l’opérateur est conservée dans le champ afin qu’il puisse la corriger ou réessayer immédiatement sans ressaisie.

## 10. Aide et documentation (*Help and documentation*)
- **Aide contextuelle intégrée** : phrase explicative directement sous le titre du seuil de batterie, consignes dynamiques dans la barre d’action de mission (*« Sélectionnez au moins 1 robot pour lancer une mission. »*), infobulles sur les cartes et repères.
- **Documentation du projet** : ce document ([usability-heuristics.md](file:///mnt/c/Users/Margot/INF3995-102/website/docs/usability-heuristics.md)) et le contrat d’API ([api-contract.md](file:///mnt/c/Users/Margot/INF3995-102/website/docs/api-contract.md)) décrivent l’ensemble des comportements et contraintes de l’interface.
