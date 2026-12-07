# SURGISUTURE AI — Behavior Learning Dataset Schema (`surgisuture_lerobot_v1`)

## 1. Objectif & Compatibilité
Le module `surgisuture_learning` (`episode_recorder_node`) enregistre les démonstrations Master-Slave et les épisodes supervisés de la machine à états (00..19) dans un format synchronisé à **20 Hz**, directement exploitable pour **Behavior Cloning (BC)**, **ACT (Action Chunking with Transformers)**, **Diffusion Policy** et **LeRobot**.

## 2. Séparation stricte Commande vs Observation (Honnêteté matérielle)
Le gripper est actionné par un servomoteur **MG996R 360° sans capteur de position**. En conséquence :
- `gripper_has_position_sensor` est fixé à `false`.
- `gripper_measured_position` est **systématiquement `null`** (aucune position mesurée du gripper n'est jamais inventée).
- `gripper_command` est enregistré exclusivement dans le vecteur **`action`** (dimension 7 : `6 commandes articulaires + 1 commande gripper`).

## 3. Arborescence des épisodes
```text
datasets/surgisuture_episodes/
└── <mission_id>/
    ├── ep_001_Episode_001_Go_Home/
    │   ├── trajectory.jsonl       # Enregistrement complet horodaté image par image
    │   ├── episode_arrays.npz     # Tenseurs NumPy alignés (observation_state, action, timestamp_ns)
    │   └── metadata.json          # Métriques de synchro (jitter ms), statut SUCCESS/FAILED/ABORTED
    ├── ep_002_Episode_002_Needle_Approach/
    ├── ep_003_Episode_003_Needle_Grasp/
    └── ...
```

## 4. Spécification des champs synchronisés

| Champ | Groupe | Dimensions / Type | Source ROS 2 |
|---|---|---|---|
| `timestamp_ns` | Temps | `int64` (ns) | Horloge ROS 2 / `/clock` |
| `mission_id`, `episode_id` | Méta | `string` | Paramètres / `/suturing/fsm/episode_event` |
| `fsm_state_id`, `fsm_state_name` | État FSM | `int (0..19)`, `string` | `/suturing/fsm/state` |
| `master_joint_positions_rad` | Observation Master | `float[7]` ou `null` | `/teleop/joint_feedback` (7 potentiomètres) |
| `slave_measured_joint_positions_rad` | Observation Slave | `float[6]` | `/joint_states` (6 MG996R feedback analogique) |
| `gripper_measured_position` | Observation | **`null`** | *Aucun capteur physique sur MG996R 360°* |
| `pwm_commands_us` | Action bas niveau | `int[7]` ou `null` | `/hardware/pca9685/pwm_commands` |
| `gripper_command` | Action | `float` | `/gripper_controller/joint_trajectory` |
| `ee_pose_world` | Observation | `float[7]` (`xyz + quat`) | TF2 `base_link -> tool0` |
| `estimated_needle_pose_world` | Observation | `float[7]` (`xyz + quat`) | `/suturing/needle_pose` |
| `camera_frame_ref` | Observation visuelle | `string` ou `null` | `/camera/image_raw` (Logitech C920) |
| `target_entry_xyz`, `target_exit_xyz` | Cible | `float[3]` × 2 | `/suturing/target_points` (`SuturingPointPair`) |
| `collision_event`, `contact_distance_mm` | Sécurité | `bool`, `float` | `/suturing/collision_alarm`, `/suturing/contact_state` |
| `operator_intervention` | Supervision | `bool` | `/suturing/fsm/state` (`19_ERROR_RECOVERY`) |

## 5. Tenseurs NumPy pour entraînement ACT / Diffusion Policy (`episode_arrays.npz`)
- `observation_state`: `(T, 20)` = `[slave_q(6), ee_pose(7), needle_pose(7)]`
- `action`: `(T, 7)` = `[target_q(6), gripper_command(1)]`
- `timestamp_ns`: `(T,)` (`int64`)

## 6. Extension `surgisuture_lerobot_v2_fem` (Forces de réaction & Déformation FEM)
Lors de la co-simulation Gazebo + FEM 3D (`use_fem_cosim:=true`), chaque trame inclut également :
- `reaction_wrench_n_nm` (`float[6]`, `[Fx, Fy, Fz, Tx, Ty, Tz]` depuis `/cosim/reaction_wrench`)
- `interaction_regime` (`FREE_SPACE | SURFACE_INDENTATION | PENETRATION_AND_TRAVERSAL | EXIT_BREAKTHROUGH`)
- `punctured` (`bool`), `penetration_depth_mm` (`float`)
- `max_silicone_deformation_mm` (`float`), `incision_opening_mm` (`float`)
- Tenseur dense étendu dans `episode_arrays.npz` : `observation_state (T, 27) = [slave_q(6), ee_pose(7), needle_pose(7), reaction_wrench(6), max_deformation_mm(1)]`.
