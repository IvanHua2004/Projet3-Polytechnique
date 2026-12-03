# Carte sémantique et détection d'objets d'intérêt

Chaque robot repère les objets d'intérêt avec sa caméra RGB (`rgb_image`) et son
balayage LiDAR (`scan`). Il les place dans le repère `map`, puis le site web les
affiche en marqueurs sur la carte 2D partagée (`/carte`) et les garde avec la
mission (`/historique`).

## Catégories et modèles

Trois catégories, chacune avec plusieurs modèles Gazebo dans
`go2_sim_world/models` :

| Catégorie (`category`) | Libellé UI | Badge | Modèles | Taille réelle |
|---|---|---|---|---|
| `hazard` | Extincteur | `E` (`#ef4444`) | `fire_extinguisher`, `fire_extinguisher_large` | 0,43 et 0,60 m de haut |
| `pillar` | Cône de signalisation | `▲` (`#f97316`) | `construction_cone`, `construction_cone_small` | 1,09 et 0,76 m de haut |
| `crate` | Boîte en carton | `C` (`#a16207`) | `cardboard_box`, `cardboard_box_cube`, `cardboard_box_tall` | 1,0 × 0,8 × 0,6 m, cube de 0,5 m, 0,6 × 0,5 × 0,9 m |

Les variantes reprennent le mesh et la texture du modèle Fuel d'origine, mis à
l'échelle. Tous les modèles ont l'origine au sol et une collision primitive
(boîte ou cylindre), que `go2_sim_tools` lit comme obstacle.

Les **distracteurs** ont la couleur d'une catégorie sur une autre forme. Ils ne
doivent jamais être signalés : `chair_wood` (bois, teinte du carton),
`chair_red` (rouge extincteur), `traffic_barrel` (orange et blanc, que
Gazebo rend dans la teinte du carton, avec la silhouette d'une boîte) et
`trash_bin` (bleu, forme d'extincteur).

Chaque monde généré (`generate_world.py`) tire un modèle par catégorie et deux
distracteurs. On peut en ajouter d'autres depuis l'interface (voir plus bas).

Le LiDAR ne retient que les retours entre 0,30 et 0,75 m du sol
(`pointcloud_to_laserscan.yaml`). Un objet qui ne dépasse pas 0,30 m n'a donc
aucune distance mesurée et n'est pas détecté ; jusqu'à 0,4 m environ, ses
retours sont rares. Tous les modèles ci-dessus mesurent au moins 0,43 m.

Les chaises ont une collision pleine (une boîte de 0,92 m) sous leur cadre
ouvert : `go2_sim_tools` ne lit que des boîtes et des cylindres, et un Go2 ne
passe pas sous une chaise. Le LiDAR, lui, voit le cadre.

## Détection sur le robot (`go2_semantic_mapping`, C++)

Le nœud `semantic_detector` traite une image sur deux de la caméra à 5 Hz
(période de 0,35 s), avec le scan le plus proche dans le temps
(`ApproximateTime`, 0,1 s d'écart au plus).

1. **Couleur** (`color_segmenter.cpp`) : un masque HSV par catégorie. Les
   plages de teinte (OpenCV, 0 à 179) se suivent sans trou : `hazard` 0-3 et
   165-179, `pillar` 4-14, `crate` 15-28. Un seuil de luminosité est propre à
   chaque catégorie, parce que la teinte d'un pixel sombre ne veut rien dire.
   L'extincteur est rendu très sombre (V médian 36), donc seul `hazard`
   descend à V = 15 (40 pour le cône, 30 pour le carton). Les morceaux d'un
   même objet sont regroupés (les bandes blanches du cône le coupent en trois).
2. **Forme** (`shape_analysis.cpp`) : rapport hauteur/largeur, rétrécissement
   vers le haut (`taper`) et remplissage. Un cône s'affine, un baril ne
   s'affine pas. Une chaise ne remplit pas son cadre, une boîte le remplit.
   Une boîte a sa couleur de haut en bas : entre la première et la dernière
   ligne couverte, les lignes couvertes sur moins de 25 % de la largeur du
   blob ne doivent pas dépasser 5 % de sa hauteur (`gaps`). Les deux bandes
   blanches du baril en font 0,2 et l'écartent. Le cône et l'extincteur n'ont
   pas cette limite, puisque le cône a lui aussi des bandes blanches.
   Les blobs coupés par le bord de l'image sont ignorés.
   - **Texture** : les objets d'intérêt sont des maillages texturés, alors
     qu'un obstacle ajouté depuis le site est d'une seule couleur, au choix de
     l'utilisateur (orange `#e6661a` par défaut, que l'ombrage de Gazebo rend
     dans la teinte du carton). Gazebo peint chaque face plane d'un tel
     obstacle d'une seule couleur exacte. Si les 4 couleurs les plus fréquentes
     d'un blob en couvrent plus de 70 %, c'est un obstacle uni, pas un objet
     d'intérêt. Mesuré de 1,6 à 6,5 m : 81 % ou plus pour les obstacles unis,
     22 % au plus pour le carton, 16 % pour le cône et 54 % pour l'extincteur,
     rendu si sombre que sa texture garde peu de couleurs distinctes.
     Sans ce test, une boîte unie orange, jaune ou brune passait pour une boîte
     en carton, et une boîte rouge pour un extincteur. Sur le vrai robot, le
     bruit de la caméra rend tout objet « texturé » : le test n'écarte alors
     rien.
3. **Distance, contrôlée par la taille** (`localization.cpp`) : un objet de
   `h` mètres à `d` mètres mesure `focale × h / d` pixels. La taille réelle de
   la catégorie (`SizeRule`, dans `constants.hpp`) donne donc une fenêtre de
   distances possibles. On retient le retour LiDAR le plus proche **dans
   cette fenêtre**, et dans le cône d'azimut du blob.
   - Un retour plus loin est un mur derrière l'objet. Plus proche, c'est
     autre chose devant lui.
   - S'il n'y a aucun retour dans la fenêtre, il n'y a pas de détection.
   - Le retour retenu doit se détacher de son fond. Juste à côté du blob, de
     chaque côté, le retour le plus lointain doit être au moins 0,1 m plus loin
     que la face. Sur un mur, il ne l'est pas : le blob était quelque chose que
     le LiDAR ne voit pas, et ce serait un fantôme. En contrepartie, un objet
     collé à un mur ou à un autre obstacle n'est pas détecté.
   - Les hauteurs réelles de l'extincteur (0,43 et 0,60 m) et du cône (0,76
     et 1,09 m) sont disjointes, et les fenêtres (0,28-0,72 m contre
     0,66-1,35 m) ne partagent que 0,66-0,72 m. Un extincteur dont l'ombrage
     paraît orange est donc trop petit pour passer pour un cône.
4. **Centre de l'objet** : le LiDAR touche la face avant. La position publiée
   est reculée du rayon de l'objet le long de l'azimut, si bien que deux robots
   qui voient l'objet de deux côtés tombent au même point.
5. **Repère `map`** : la caméra est placée au temps de l'image et le scan au
   temps du scan, chacun dans `map`. Une rotation du robot entre les deux ne
   décale donc pas l'azimut.
6. **Suivi** (`object_tracker.cpp`) :
   - Une détection rejoint la piste de même catégorie la plus proche à moins de
     `merge_radius` (0,8 m). Chaque piste prend au plus une détection par
     image, si bien que deux objets proches vus ensemble restent deux.
   - À chaque image, une piste non détectée alors qu'elle devait l'être compte
     une absence : elle est dans le champ, entre 1,5 et 4 m, et rien ne la
     cache dans le scan.
   - Chaque détection efface une absence. Un objet que la caméra ne saisit
     que de temps en temps reste donc ; seules les absences sans détection
     entre elles s'accumulent.
   - Une piste est publiée quand elle a `min_observations` (3) détections et
     au plus `max_miss_ratio` (2) absences par détection.
   - Une piste qui ne remplit plus ce critère après 3 absences est oubliée :
     c'est ce qui fait disparaître un fantôme.
   - Deux pistes de catégories différentes à moins de 0,3 m sont un seul objet
     lu de deux façons. La plus vue l'emporte.
7. **Publication** : `go2_msgs/msg/SemanticObjectArray` sur
   `/{robot_id}/semantic_objects` (QoS fiable, `transient_local`), dès que la
   liste change, et toutes les secondes. Le passage d'un robot à l'état
   `STARTING` vide la liste.

Une fausse piste confirmée au-delà de 4 m reste publiée tant que le robot ne
repasse pas entre 1,5 et 4 m d'elle, car c'est seulement là qu'une absence
compte.

Les paramètres ROS sont `robot_id`, `map_frame`, `camera_frame`,
`horizontal_fov`, `process_period`, `process_width`, `min_blob_area`,
`merge_radius`, `min_observations` et `max_miss_ratio`. Les seuils de couleur,
de forme, de texture et de taille sont des constantes nommées dans `constants.hpp`.

### Coût en simulation

La caméra RGB (`unitree_go2_gazebo.xacro`) tourne à 320 × 240 et 5 Hz, sans
visualisation. Le détecteur travaille de toute façon à 320 px de large, sur
une image sur deux. À 640 × 480 et 10 Hz, les deux caméras faisaient rendre à Gazebo
huit fois plus de pixels et ralentissaient toute la simulation. Pour une
exploration sans carte sémantique, `disable_camera:=true` retire la caméra et
le détecteur.

## Site web

- **Backend** (`robot_client.py`) :
  - Il s'abonne à `/{robot_id}/semantic_objects` par rosbridge, et rejette les
    catégories inconnues et les positions non finies.
  - Il fusionne les objets de robots **différents**, de même catégorie, à moins
    de 1,0 m. Deux objets d'un même robot ne fusionnent jamais : son suivi l'a
    déjà fait.
  - Un marqueur garde l'identifiant du premier robot (`go2_1:pillar:3`), donc
    il ne change pas quand un autre robot le voit aussi.
  - La liste est exposée par `GET /api/semantic-objects` et l'événement
    Socket.IO `semantic_objects_update`, envoyé aussi à la connexion.
  - Le démarrage d'une mission vide la carte. À la fin, la mission garde les
    objets trouvés par ses propres robots.
- **Carte** (`/carte`) : un badge par objet, avec une infobulle qui donne la
  position, la confiance et les robots qui l'ont vu, plus une légende des
  catégories.
- **Ajout d'objets** (simulation seulement) : dans la palette « Obstacle ou
  objet à ajouter », le bouton **Objet** propose les objets d'intérêt et les
  distracteurs.
  - On glisse l'objet sur la carte, ou on clique pour le poser. Le chemin est
    celui des obstacles : `POST /api/obstacles` avec `model`, puis le service
    `/spawn_obstacle` (champ `model`), puis `obstacle_bridge`, qui crée
    `model://<nom>` dans Gazebo.
  - Le pont garde la même distance aux murs et aux robots que pour un
    obstacle. L'empreinte vient des collisions du modèle (`model_reach`).
  - Un objet posé apparaît en pointillés sur la carte : c'est la vérité
    terrain à laquelle comparer les marqueurs détectés.
