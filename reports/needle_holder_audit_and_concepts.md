# SURGISUTURE AI — Audit Existant & Étude Comparative des Concepts de Support d'Aiguille

**Date :** 2026-12-07  
**Workspace :** `/home/team/surgisuture_ws`  
**Cadre :** Démonstrateur de recherche sur support synthétique en silicone sous supervision humaine.

---

## 1. Audit du projet existant (aucun package dupliqué)

| Package existant | État avant intervention | Réutilisation / Extension prévue |
|---|---|---|
| `surgisuture_description` | URDF/Xacro 6-DOF + pince (`surgisuture_arm.urdf`, `surgisuture_arm_sim.urdf`, `surgisuture_arm.urdf.xacro`), 16 STL visuels, 9 STL collision étanches. | Conservé intact ; ajout du repère alias `gripper_link` (lié à `link_6` / `tool0`) dans la chaîne TF. |
| `surgisuture_simulation` | Monde Gazebo Harmonic `surgisuture_training.world.sdf`, maquette silicone `165.56 × 116.75 × 10 mm` (`z_surface = 0.080 m`), aiguille courbe `R = 16 mm`, 7 nœuds ROS 2, `kinematics.py`. | Étendu avec les modèles `needle_holder`, `needle_reposition_station`, `workstation`, la config `workstation_zones.yaml` et le diffuseur TF des 9 repères. |
| `surgisuture_interfaces` | `SuturingPointPair.msg`, `ExecuteSuturingStep.action`, `JointFeedbackState.msg`, `SafetyState.msg`, `SetArmState.srv`, `TriggerEStop.srv`. | Réutilisé directement (aucun doublon). |
| `surgisuture_mission` | Scaffold `ament_python` prêt à être peuplé. | Implémentation de la machine à états ROS 2 à **20 états** (`00 INITIALIZATION` → `19 ERROR_RECOVERY`). |
| `surgisuture_learning` | Scaffold `ament_python` prêt à être peuplé. | Implémentation du module d'enregistrement d'épisodes synchronisé (`episode_recorder_node`, format compatible LeRobot / ACT / Diffusion Policy). |
| `surgisuture_teleop` / `surgisuture_hardware` / `surgisuture_control` | Pipelines Master-Slave ESP32 et `JointSafetyGuard` C++. | Indépendants de la simulation Gazebo ; interfaces `/joint_states`, `teleop/joint_feedback` compatibles avec l'enregistreur d'épisodes. |

---

## 2. Dimensions réelles extraites de la CAO & Paramètres à mesurer

### 2.1 Dimensions extraites de `SURGISUTURE_Assemblage_V2.step` (non inventées)
- **Corps de pince (`link_6`) :** cylindre `Ø84.0 mm` (longueur `101.8 mm`, capot guide à `x = 80.22 mm`).
- **Mors de pince (`P_12_Coulisseau_et_mors_1/2`) :**
  - Dépassement devant le capot : **`42.00 mm`** (`x = 80.22` à `122.22 mm`).
  - Extrémité utile des doigts (`x > 114.8 mm`) : longueur `7.40 mm`, épaisseur par doigt **`5.00 mm`** (`Y`), hauteur **`8.00 mm`** (`Z`).
  - Course de chaque mors : `0.0` à `6.0 mm` (ouverture totale `0..12.0 mm`).
  - **Encombrement extérieur doigts ouverts au maximum :** `2 × (6.0 + 5.0) = 22.0 mm` → **fenêtre de dégagement centrale requise ≥ 26.0 mm** (retenue : **`28.0 mm`**).
- **Maquette silicone (mesures utilisateur) :** `165.56 × 116.75 × 10.0 mm`, placée en Zone C sur socle `70 mm` (`z_surface = 0.080 m`).

### 2.2 Dimensions de l'aiguille chirurgicale (paramètres configurables — à confirmer au pied à coulisse)
Les dimensions physiques exactes de l'aiguille réelle n'étant pas présentes dans le STEP du bras, le modèle CAO du support est **100 % paramétrique** (`cad/params_needle_holder.yaml`) avec les valeurs de référence actuelles (aiguille 3/8 de cercle) :
- `needle_radius_mm = 16.0` *(à mesurer : rayon de courbure réel de l'aiguille utilisée)*
- `needle_arc_deg = 150.0` *(à mesurer : 135° pour 3/8 de cercle ou 180° pour 1/2 cercle)*
- `needle_wire_diameter_mm = 1.4` *(à mesurer au micromètre/pied à coulisse ; ex. 0.7–1.2 mm pour aiguille 2-0 / 3-0)*

---

## 3. Étude comparative des 3 concepts mécaniques

| Critère (note /5) | Concept 1 : Rainure courbée continue | Concept 2 : Deux points de maintien passif (berceau ouvert en V + capot de pointe) | Concept 3 : Station de repositionnement multi-logements orientés (3 baies) |
|---|---|---|---|
| **Stabilité & répétabilité de pose** | 4/5 — bon maintien sur toute la courbe mais sensible aux tolérances d'impression 3D | **5/5** — appui isostatique sur 2 encoches en V auto-centreuses + butée arrière | **5/5** — même géométrie en V auto-centreuse déclinée sur 3 angles (`-20°`, `0°`, `+20°`) |
| **Accessibilité & dégagement du gripper (`22 mm` ouvert)** | 2/5 — les parois latérales continues gênent la fermeture des mors (`5 mm` chacun) et risquent l'interférence | **5/5** — dégagement central libre de **`28.0 mm` × `14.0 mm`**, approche verticale et latérale sans collision | **4.5/5** — dégagement central identique de `28.0 mm`, entraxe inter-baies de `38.0 mm` |
| **Protection de la pointe** | 3/5 — pointe exposée en bout de rainure si non capotée | **5/5** — poche de protection fermée côté pointe (`+Y`) avec chanfrein d'entrée | **4.5/5** — poche de protection intégrée sur chaque baie |
| **Simplicité d'impression 3D (sans supports)** | 3/5 — rainure courbe fine difficile en buse 0.4 mm | **5/5** — géométrie prismatique imprimable à plat sans supports, 4 trous M4 | **4.5/5** — monobloc imprimable à plat sans supports, 4 trous M4 |
| **Visibilité caméra Logitech C920 (vue de dessus)** | 2.5/5 — aiguille encastrée dans la matière | **5/5** — corps central de l'aiguille suspendu à l'air libre au-dessus d'un fond contrasté sombre | **4.5/5** — 3 baies clairement indexées avec contraste élevé |
| **Repositionnement entre épisodes** | 2/5 — un seul angle fixe | 3.5/5 — repositionnement à angle unique | **5/5** — ré-orientation multi-angles (`-20°`, `0°`, `+20°`) pour ré-alignement de prise |

### Sélection retenue (architecture complémentaire Zones B + D)
- **Zone B (Station de stockage principale) :** **Concept 2** — *Support à deux points de maintien passif en V, fenêtre de préhension centrale libre de `28 mm`, poche de protection de pointe, fond contrasté et embase stable à 4 perçages M4 (`68 × 54 × 74 mm`)*.
- **Zone D (Station de repositionnement et de dépôt) :** **Concept 3** — *Station multi-logements dérivée directement du Concept 2, intégrant 3 berceaux ouverts orientés (`-20°`, `0°`, `+20°`) pour permettre le dépôt, le redressement et la reprise propre de l'aiguille entre deux paires de points de suture*.

---

## 4. Organisation vérifiée de la plateforme en 4 zones (repère `base_link` / `world`)

| Zone | Fonction | Coordonnées `(x, y, z)` m | Hauteur de travail `z` | Erreur IK | Dégagement auto-collision min |
|---|---|---|---:|---:|---:|
| **Zone A** | Position `HOME` | `(0.340, -0.030, 0.160)` | `0.160 m` | `0.001 mm` | `> 100 mm` |
| **Zone B** | Stockage aiguille (Concept 2) | `(0.310, +0.165, 0.000)` | `0.090 m` | `< 0.002 mm` | `> 11.0 mm` |
| **Zone C** | Peau silicone (`165.56 × 116.75 × 10 mm`) + incision | `(0.350, -0.030, 0.000)` | `0.080 m` | `< 0.002 mm` | `10.1–11.1 mm` |
| **Zone D** | Station repositionnement 3 baies (Concept 3) | `(0.280, -0.195, 0.000)` | `0.090 m` | `< 0.001 mm` | `11.1 mm` |
