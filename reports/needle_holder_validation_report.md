# SURGISUTURE AI — Rapport de Validation (Support d'Aiguille, Plateforme 4 Zones, FSM 20 États & Apprentissage)

**Date :** 2026-12-07  
**Cadre :** Démonstrateur de recherche sur support synthétique en silicone sous supervision humaine.

---

## 1. Synthèse mesurable des 12 tests de validation

| # | Test | Méthode de mesure | Résultat mesuré | Statut |
|---|---|---|---|---|
| **1** | Validation géométrique du support d'aiguille & station | Analyse maillages OpenCASCADE / Trimesh + STEP | Zone B (`68.0 × 54.0 × 111.0 mm`, collision étanche), Zone D (`132.0 × 62.0 × 111.0 mm`, collision étanche), assemblage STEP (`698 Ko`, 14 617 entités) | **PASS** |
| **2** | Accessibilité du gripper (dimensions CAO réelles) | Comparaison ouverture max mors (`22.0 × 8.0 mm`) vs fenêtre berceau (`28.0 × 16.0 mm`) | Marge latérale **`+6.0 mm`**, marge verticale **`+8.0 mm`** sous l'aiguille | **PASS** |
| **3** | Validation cinématique 6-DOF (Zones A, B, C, D) | Solveur IK borné sur 12 points clés couvrant les 4 zones | Erreur IK **`0.0005` à `0.0013 mm`**, 100 % dans les limites articulaires | **PASS** |
| **4** | Préhension en simulation | `needle_attachment_manager` + Gazebo Harmonic `DetachableJoint` + `gripper_controller` | Services `/suturing/needle/attach` & `/release` validés ; `gripper_controller` actif sous Gazebo | **PASS** |
| **5** | Retrait sans collision | Enveloppes convexes exactes sur toute la trajectoire interpolée multi-zones | Dégagement non-adjacent minimal **`+10.12 mm`** (`0` interpénétration) | **PASS** |
| **6** | Repositionnement de l'aiguille (Zone D) | Trajectoire Zone C → Zone D (`[0.280, -0.195, 0.090]`, 3 baies `-20°/0°/+20°`) → reprise → Paire 1 | Erreur IK **`0.0005–0.0007 mm`**, dégagement **`+11.06` à `+62.47 mm`** | **PASS** |
| **7** | Répétabilité | 10 résolutions IK avec perturbations aléatoires (`σ = 0.12 rad`) en Zone B | Moyenne **`0.0003 mm`**, max **`0.0004 mm`**, écart-type **`0.0001 mm`** | **PASS** |
| **8** | Transitions entre les 20 états de la FSM | Exécution complète sur 2 paires de suture (`00` → `18`, boucle `13 → 14 → 15 → 09`) | Les **19 états nominaux (`00..18`)** parcourus en **22 transitions** sans erreur | **PASS** |
| **9** | Interruption opérateur, collision, timeout & récupération | Déclenchement `operator_abort`, `trigger_collision`, `check_timeout` → `19_ERROR_RECOVERY` → `operator_recover` | Arrêt mouvement immédiat (`motion_halted=True`) et reprise propre vers `01_GO_HOME` | **PASS** |
| **10** | Enregistrement des épisodes (`surgisuture_learning`) | Exécution en direct `mission_fsm_node` + `episode_recorder_node` | **4 épisodes segmentés** écrits (`trajectory.jsonl`, `episode_arrays.npz` `(T,20)/(T,7)`, `metadata.json`), `gripper_measured_position = null` vérifié sur 100 % des trames | **PASS** |
| **11** | Synchronisation des données (20 Hz) | Mesure horodatage `timestamp_ns` sur épisodes enregistrés | Période moyenne **`49.987 ms`** (cible `50.000 ms`), gigue max **`1.14–6.68 ms`** | **PASS** |
| **12** | Intégration complète Gazebo Harmonic + 9 repères TF | Lancement en direct `surgical_training.launch.py use_gazebo:=true` | **9/9 repères TF** vérifiés, **6 modèles** chargés, `gz_ros_control` + `joint_state_broadcaster` + `joint_trajectory_controller` + `gripper_controller` **tous configurés et activés**, 0 erreur `Physics.cc` | **PASS** |

---

## 2. Vérification des 9 repères TF (`base_link` comme origine)

| Repère TF | Position vérifiée en direct `(x, y, z)` m |
|---|---|
| `base_link` | `(0.0000, 0.0000, 0.0000)` |
| `gripper_link` | `(0.2926, -0.0300, 0.1333)` *(dynamique, attaché à `link_6`)* |
| `needle_holder_frame` | `(0.3100, +0.1650, 0.0000)` |
| `needle_grasp_frame` | `(0.3100, +0.1650, 0.0900)` |
| `needle_frame` | `(0.3100, +0.1650, 0.1060)` *(suit `tool0` dès que saisie)* |
| `needle_reposition_frame` | `(0.2800, -0.1950, 0.0900)` |
| `silicone_frame` | `(0.3500, -0.0300, 0.0800)` |
| `incision_frame` | `(0.3500, -0.0300, 0.0800)` |
| `suture_target_frame` | `(0.3500, -0.0300, 0.0800)` *(mis à jour depuis `/suturing/target_points`)* |

---

## 3. Rappel des limites physiques & paramètres à confirmer avant fabrication
1. **Simulation rigide v1 :** Les mouvements sur silicone en simulation rigide ne représentent pas une pénétration ni une déformation viscoélastique réaliste des tissus ; les collisions restent actives.
2. **Dimensions aiguille réelle :** Confirmer `radius_mm`, `arc_deg` et `wire_diameter_mm` dans `cad/params_needle_holder.yaml` au pied à coulisse avant impression 3D définitive.
3. **Capteur gripper :** Le MG996R 360° ne disposant pas de capteur de position, le dataset sépare strictement `gripper_command` (action) de `gripper_measured_position = null` (observation).
