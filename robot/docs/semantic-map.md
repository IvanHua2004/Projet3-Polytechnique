# Carte sémantique et détection d'objets d'intérêt

Le système détecte et localise des objets d'intérêt prédéfinis à l'aide de la caméra RGB simulée (`rgb_image`) et du balayage LiDAR (`scan`), puis les projette en marqueurs sémantiques sur la carte 2D partagée de l'interface web (`/carte`).

## Catégories d'objets d'intérêt déclarées

| Catégorie (`category`) | Libellé UI | Couleur Gazebo (`RGB`) | Plage HSV (Teinte / Sat.) | Badge UI | Description |
|---|---|---|---|---|---|
| `hazard` | Zone de danger | Rouge (`0.90 0.12 0.12`) | `H <= 16°` ou `H >= 335°`, `S >= 0.45` | `!` (`#ef4444`) | Matière dangereuse ou obstacle critique |
| `pillar` | Pilier / Balise | Orange (`0.90 0.55 0.15`) | `18° <= H <= 50°`, `S >= 0.45` | `P` (`#f59e0b`) | Pilier structurel ou balise de repérage |
| `medkit` | Trousse médicale | Vert (`0.15 0.75 0.30`) | `90° <= H <= 165°`, `S >= 0.35` | `+` (`#22c55e`) | Équipement médical ou point sûr |
| `crate` | Caisse | Bleu (`0.15 0.40 0.85`) | `195° <= H <= 255°`, `S >= 0.35` | `C` (`#3b82f6`) | Caisse de ravitaillement ou équipement |

Les murs (`0.55 0.58 0.62`) et le sol (`0.80 0.80 0.80`) ont une faible saturation (`S < 0.35`) et sont ignorés.

## Architecture du pipeline

1. **Détection et localisation (`go2_bringup/scripts/semantic_detector_node.py`)** :
   - Souscrit à `rgb_image` (`sensor_msgs/msg/Image`) et `scan` (`sensor_msgs/msg/LaserScan`).
   - Segmente les régions connexes par catégorie HSV (`go2_bringup/go2_bringup/semantic_detector.py`).
   - Calcule l'angle azimutal (*bearing*) via le modèle sténopé (`horizontal_fov = 1.367 rad`) et estime la distance à partir des rayons `LaserScan` correspondants.
   - Projette la position `(x, y)` dans le repère `map` grâce à TF (`map -> camera_link`) et fusionne les détections répétées dans un rayon de `1.0 m` (confirmation après `2` observations).
   - Publie `go2_msgs/msg/SemanticObjectArray` sur `/{robot_id}/semantic_objects`.
2. **Agrégation backend (`website/backend/robot_client.py`)** :
   - Souscrit à `/{robot_id}/semantic_objects` via `rosbridge` (`topics_sub_glob` autorise `/*/semantic_objects`).
   - Fusionne les détections entre robots dans un rayon de `1.0 m`, expose `GET /api/semantic-objects` et diffuse `semantic_objects_update` par Socket.IO.
3. **Affichage UI (`website/frontend/src/app/pages/carte-page/`)** :
   - Projette chaque objet sur la carte 2D partagée avec son badge de catégorie et affiche la liste consultable (catégorie et position `(x, y)` en mètres) dans le panneau latéral.
