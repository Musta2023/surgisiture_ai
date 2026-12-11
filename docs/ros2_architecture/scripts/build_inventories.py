#!/usr/bin/env python3
"""Generate audited ROS 2 architecture inventories & Dashboard JSON contract.

Outputs inside docs/ros2_architecture/:
  - nodes_inventory.csv
  - topics_inventory.csv
  - services_inventory.csv
  - actions_inventory.csv
  - interfaces_inventory.json
  - dashboard_data_contract.json
"""

from __future__ import annotations

import csv
import glob
import json
import os

WS = '/home/team/surgisuture_ws'
DOCS_DIR = os.path.join(WS, 'docs', 'ros2_architecture')
os.makedirs(DOCS_DIR, exist_ok=True)


# =============================================================================
# 1. AUDITED NODES INVENTORY (verified directly from source code & runtime)
# =============================================================================
NODES = [
    {
        'node_name': '/master_teleop_node',
        'package': 'surgisuture_teleop',
        'language': 'Python',
        'source_file': 'src/surgisuture_teleop/surgisuture_teleop/master_teleop_node.py',
        'function': 'Pont série USB 100 Hz (ESP32 V2 CRC-8 / V1 XOR), mapping articulaire 6-DOF, modes sûrs (DISARMED/CALIBRATION/TELEOPERATION/PAUSED/SIMULATION_ERROR), télémétrie synchronisée.',
        'subscribers': '/joint_states',
        'publishers': '/forward_position_controller/commands; /joint_trajectory_controller/joint_trajectory; /master/joint_states; /master_teleop/sync_telemetry; /master_teleop/diagnostics',
        'services': '/calibrate_master_zero; /teleop/arm; /teleop/disarm; /teleop/pause; /teleop/resume',
        'actions': 'Aucun',
        'frequency_hz': '100 Hz (contrôle), 50 Hz (télémétrie), 2 Hz (diagnostics)',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/master_slave_teleop_node',
        'package': 'surgisuture_teleop',
        'language': 'Python',
        'source_file': 'src/surgisuture_teleop/surgisuture_teleop/master_slave_teleop_node.py',
        'function': 'Orchestrateur mono-axe couche B (banc test ESP32 Master GPIO25 -> ESP32 Slave GPIO12) avec filtrage EMA, deadband et profil S-curve.',
        'subscribers': 'hardware/esp32_master/raw_adc; hardware/esp32_master/status',
        'publishers': 'comm_test/target_angle; teleop/joint_feedback',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': '50 Hz',
        'status': 'Implémenté mais non validé en exécution complète 6-DOF',
    },
    {
        'node_name': '/teleop_benchmark_node',
        'package': 'surgisuture_teleop',
        'language': 'Python',
        'source_file': 'src/surgisuture_teleop/surgisuture_teleop/teleop_benchmark.py',
        'function': 'Outil CLI de mesure de latence logicielle (P50/P95/P99), bruit stationnaire, erreur de suivi et Real Time Factor Gazebo.',
        'subscribers': '/master_teleop/sync_telemetry; /master/joint_states; /joint_states; /clock',
        'publishers': 'Aucun (export JSON)',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': 'Événementiel (callbacks)',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/teleop_axis_calibrator',
        'package': 'surgisuture_teleop',
        'language': 'Python',
        'source_file': 'src/surgisuture_teleop/surgisuture_teleop/teleop_calibrate_axes.py',
        'function': 'Assistant interactif de calibration axe par axe des signes de rotation (+1/-1) entre Master physique et Slave virtuel.',
        'subscribers': '/master/joint_states; /joint_states',
        'publishers': 'Aucun (appel paramètres ROS 2)',
        'services': 'Client /master_teleop_node/set_parameters',
        'actions': 'Aucun',
        'frequency_hz': 'Interactif',
        'status': 'Implémenté mais non validé en exécution',
    },
    {
        'node_name': '/esp32_master_bridge',
        'package': 'surgisuture_hardware',
        'language': 'C++',
        'source_file': 'src/surgisuture_hardware/src/esp32_master_bridge.cpp',
        'function': 'Driver couche C POSIX série CRC16-CCITT pour lecture ADC mono-canal ESP32 Master (banc test GPIO25) + statut matériel et watchdog.',
        'subscribers': 'Aucun (port série POSIX)',
        'publishers': 'hardware/esp32_master/raw_adc; hardware/esp32_master/status',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': '100 Hz (poll), 10 Hz (statut)',
        'status': 'Implémenté mais non validé en exécution 6-DOF',
    },
    {
        'node_name': '/esp32_comm_test_bridge',
        'package': 'surgisuture_hardware',
        'language': 'C++',
        'source_file': 'src/surgisuture_hardware/src/esp32_comm_test_bridge.cpp',
        'function': 'Pont série de test isolé Jetson <-> ESP32 Slave (1 servo GPIO12, protocole CRC16, armement sécurisé et E-Stop logiciel).',
        'subscribers': 'comm_test/target_angle',
        'publishers': 'hardware/esp32_slave/status; hardware/joint_feedback',
        'services': 'comm_test/set_arm_state; comm_test/trigger_estop',
        'actions': 'Aucun',
        'frequency_hz': '20 Hz',
        'status': 'Implémenté (banc test matériel futur, non utilisé en Gazebo)',
    },
    {
        'node_name': '/system_diagnostics_node',
        'package': 'surgisuture_bringup',
        'language': 'Python',
        'source_file': 'src/surgisuture_bringup/surgisuture_bringup/system_diagnostics_node.py',
        'function': 'Supervision des ressources NVIDIA Jetson (RAM, disque, charge CPU, zones thermiques) et heartbeat initial de sécurité DISARMED.',
        'subscribers': 'Aucun (lecture /proc et /sys)',
        'publishers': '/diagnostics; safety/heartbeat',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': '1 Hz',
        'status': 'Implémenté et validé par tests unitaires',
    },
    {
        'node_name': '/suturing_mission_controller',
        'package': 'surgisuture_simulation',
        'language': 'Python',
        'source_file': 'src/surgisuture_simulation/scripts/suturing_mission_controller.py',
        'function': 'Contrôleur déterministe 15 étapes + 12 sous-états (préhension, pénétration, émergence FEM, relâchement physique, re-saisie dynamique et extraction courbée).',
        'subscribers': '/joint_states; /suturing/needle_owner; /suturing/needle_attached; /suturing/needle_pose; /suturing/contact_state; /cosim/emergence_state',
        'publishers': '/joint_trajectory_controller/joint_trajectory; /gripper_controller/joint_trajectory; /suturing/mission_status; /suturing/fsm/state; /suturing/fsm/episode_event; /suturing/regrasping_telemetry; (/joint_states en mode cinématique)',
        'services': 'Serveur: /suturing/mission/abort | Clients: /suturing/needle/attach; /suturing/needle/release; /suturing/needle/handoff_to_holder; /suturing/needle/handoff_to_reposition',
        'actions': 'Aucun',
        'frequency_hz': '20 Hz',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/silicone_fem_cosim_node',
        'package': 'surgisuture_simulation',
        'language': 'Python',
        'source_file': 'src/surgisuture_simulation/scripts/silicone_fem_cosim_node.py',
        'function': 'Solveur FEM tétraédrique 3D temps réel (peau silicone incisée), calcul effort/couple de réaction 6 axes, détection d\'émergence et couplage support tissulaire vers Gazebo.',
        'subscribers': '/suturing/needle_pose; /suturing/needle_attached',
        'publishers': '/cosim/reaction_wrench; /cosim/interaction_state; /cosim/emergence_state; /cosim/gz/tissue_support_state; /suturing/contact_state; /cosim/deformed_silicone_mesh; /cosim/reaction_force_marker',
        'services': '/cosim/reset_fem',
        'actions': 'Aucun',
        'frequency_hz': '25 Hz',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/needle_attachment_manager',
        'package': 'surgisuture_simulation',
        'language': 'Python',
        'source_file': 'src/surgisuture_simulation/scripts/needle_attachment_manager.py',
        'function': 'Gestionnaire atomique de transfert DetachableJoint entre Support Zone B, Gripper link_6, Station Zone D et état libre (support tissulaire FEM).',
        'subscribers': '/suturing/gz/needle/attach_state; /suturing/gz/holder/attach_state; /suturing/gz/reposition/attach_state; /suturing/gz/needle/pose',
        'publishers': '/suturing/gz/needle/attach; /suturing/gz/needle/detach; /suturing/gz/holder/attach; /suturing/gz/holder/detach; /suturing/gz/reposition/attach; /suturing/gz/reposition/detach; /suturing/needle_pose; /suturing/needle_attached; /suturing/needle_owner',
        'services': '/suturing/needle/attach; /suturing/needle/release; /suturing/needle/handoff_to_holder; /suturing/needle/handoff_to_reposition',
        'actions': 'Aucun',
        'frequency_hz': '20 Hz',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/suture_target_publisher',
        'package': 'surgisuture_simulation',
        'language': 'Python',
        'source_file': 'src/surgisuture_simulation/scripts/suture_target_publisher.py',
        'function': 'Publication latched (TRANSIENT_LOCAL) des paires entrée/sortie de suture configurées et des marqueurs RViz/Gazebo.',
        'subscribers': 'Aucun (YAML suture_targets.yaml)',
        'publishers': '/suturing/target_points; /suturing/target_markers',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': '2 Hz',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/workstation_tf_broadcaster',
        'package': 'surgisuture_simulation',
        'language': 'Python',
        'source_file': 'src/surgisuture_simulation/scripts/workstation_tf_broadcaster.py',
        'function': 'Diffusion des repères TF statiques et dynamiques de la station chirurgicale (gripper_link, needle_holder_frame, silicone_frame, incision_frame, needle_frame, needle_tip_frame, suture_target_frame).',
        'subscribers': '/suturing/target_points; /suturing/needle_attached',
        'publishers': '/tf_static; /tf',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': '20 Hz (dynamique) + statique',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/contact_monitor',
        'package': 'surgisuture_simulation',
        'language': 'Python',
        'source_file': 'src/surgisuture_simulation/scripts/contact_monitor.py',
        'function': 'Moniteur de contact géométrique/Gazebo alternatif lorsque la co-simulation FEM est désactivée (use_fem_cosim:=false).',
        'subscribers': '/suturing/needle_pose; /suturing/gz/needle/contact',
        'publishers': '/suturing/contact_state',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': 'Événementiel (sur /suturing/needle_pose)',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/robot_spawner; /silicone_model_spawner; /needle_spawner',
        'package': 'surgisuture_simulation',
        'language': 'Python',
        'source_file': 'src/surgisuture_simulation/scripts/*_spawner.py',
        'function': 'Nœuds éphémères d\'injection des entités URDF/SDF (bras, peau silicone, aiguille courbée) dans Gazebo Harmonic au démarrage.',
        'subscribers': '/robot_description (robot_spawner)',
        'publishers': 'Aucun (appel ros_gz_sim create)',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': 'One-shot au lancement',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/surgisuture_mission_fsm',
        'package': 'surgisuture_mission',
        'language': 'Python',
        'source_file': 'src/surgisuture_mission/surgisuture_mission/mission_fsm_node.py',
        'function': 'Machine à états supervisée à 20 états (00_INITIALIZATION à 19_ERROR_RECOVERY) avec validation opérateur, timeouts et événements d\'épisodes.',
        'subscribers': '/suturing/contact_state; /suturing/collision_alarm',
        'publishers': '/suturing/fsm/state; /suturing/fsm/episode_event',
        'services': 'Serveurs: /suturing/fsm/step_trigger; /suturing/fsm/operator_approve; /suturing/fsm/operator_abort; /suturing/fsm/recover | Client: /suturing/needle/attach',
        'actions': 'Aucun',
        'frequency_hz': '5 Hz',
        'status': 'Implémenté et validé par tests unitaires',
    },
    {
        'node_name': '/surgisuture_episode_recorder',
        'package': 'surgisuture_learning',
        'language': 'Python',
        'source_file': 'src/surgisuture_learning/surgisuture_learning/episode_recorder_node.py',
        'function': 'Enregistreur multi-modal synchronisé à 20 Hz vers JSONL + NumPy (.npz) compatible LeRobot / ACT / Diffusion Policy (séparation stricte observation/action).',
        'subscribers': '/suturing/fsm/state; /suturing/fsm/episode_event; /joint_states; /master/joint_states; /master_teleop/sync_telemetry; /teleop/joint_feedback; /hardware/pca9685/pwm_commands; /gripper_controller/joint_trajectory; /suturing/needle_pose; /suturing/target_points; /suturing/contact_state; /cosim/reaction_wrench; /cosim/interaction_state; /suturing/collision_alarm; /camera/image_raw',
        'publishers': '/learning/recorder_status',
        'services': '/learning/start_episode; /learning/stop_episode',
        'actions': 'Aucun',
        'frequency_hz': '20 Hz',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/surgisuture_joint_state_publisher',
        'package': 'surgisuture_description',
        'language': 'Python',
        'source_file': 'src/surgisuture_description/scripts/joint_state_gui.py',
        'function': 'Interface Tkinter autonome d\'inspection manuelle des 6 articulations + pince dans RViz2 (sans Gazebo).',
        'subscribers': 'Aucun',
        'publishers': '/joint_states',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': '30 Hz',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/robot_state_publisher',
        'package': 'robot_state_publisher (ROS 2 std)',
        'language': 'C++',
        'source_file': 'Lancé via gazebo.launch.py / surgical_training.launch.py',
        'function': 'Calcul de la cinématique directe URDF et diffusion de /robot_description, /tf et /tf_static pour tous les corps du bras.',
        'subscribers': '/joint_states',
        'publishers': '/robot_description; /tf; /tf_static',
        'services': 'Services paramètres ROS 2',
        'actions': 'Aucun',
        'frequency_hz': 'Piloté par /joint_states (50–100 Hz)',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/controller_manager; /gz_ros_control; /joint_state_broadcaster; /forward_position_controller; /joint_trajectory_controller; /gripper_controller',
        'package': 'gz_ros2_control / ros2_control',
        'language': 'C++',
        'source_file': 'src/surgisuture_simulation/config/surgisuture_controllers.yaml',
        'function': 'Pile temps réel ros2_control intégrée à Gazebo Harmonic (100 Hz) pilotant le Slave virtuel en position directe ou trajectoire.',
        'subscribers': '/forward_position_controller/commands; /joint_trajectory_controller/joint_trajectory; /gripper_controller/joint_trajectory',
        'publishers': '/joint_states; /dynamic_joint_states; /joint_trajectory_controller/controller_state',
        'services': '/controller_manager/list_controllers; /controller_manager/switch_controller; /controller_manager/list_hardware_interfaces',
        'actions': '/joint_trajectory_controller/follow_joint_trajectory; /gripper_controller/follow_joint_trajectory',
        'frequency_hz': '100 Hz (boucle contrôle), 50–100 Hz (feedback)',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/ros_gz_bridge (ou /clock_bridge)',
        'package': 'ros_gz_bridge',
        'language': 'C++',
        'source_file': 'src/surgisuture_simulation/config/ros_gz_bridge.yaml',
        'function': 'Passerelle bidirectionnelle ROS 2 DDS <-> Gazebo Transport (/clock, DetachableJoint, pose aiguille, capteurs contact, état support tissulaire FEM).',
        'subscribers': 'Topics ROS_TO_GZ (attach/detach, tissue_support_state)',
        'publishers': 'Topics GZ_TO_ROS (/clock, attach_state, needle/pose, contacts)',
        'services': 'Aucun',
        'actions': 'Aucun',
        'frequency_hz': '1000 Hz (/clock), 25–100 Hz (états/contacts)',
        'status': 'Implémenté et validé en exécution',
    },
    {
        'node_name': '/surgisuture_vision_node (Planifié)',
        'package': 'surgisuture_vision',
        'language': 'Python',
        'source_file': 'src/surgisuture_vision/ (squelette package)',
        'function': 'Segmentation de l\'incision et détection de l\'aiguille via caméra (Logitech C920 / MaixSense A075V) pour génération dynamique des cibles.',
        'subscribers': '/camera/image_raw (planifié)',
        'publishers': '/suturing/target_points; /vision/incision_mask (planifiés)',
        'services': 'À définir',
        'actions': 'Aucun',
        'frequency_hz': 'À définir (15–30 Hz cible)',
        'status': 'Planifié pour intégration future',
    },
    {
        'node_name': '/dashboard_ws_bridge (Planifié)',
        'package': 'À définir (ex. surgisuture_dashboard_bridge)',
        'language': 'Python',
        'source_file': 'Non implémenté (contrat spécifié Chapitre 13)',
        'function': 'Passerelle découplée ROS 2 -> JSON/WebSocket (20 Hz proposé) vers le Dashboard externe et le Digital Twin Web.',
        'subscribers': '/master_teleop/sync_telemetry; /master/joint_states; /joint_states; /tf; /suturing/mission_status',
        'publishers': 'Flux WebSocket JSON vers Dashboard externe',
        'services': 'Aucun (lecture seule ou commandes supervisées à convenir)',
        'actions': 'Aucun',
        'frequency_hz': '20 Hz (proposé, non mesuré)',
        'status': 'Planifié pour intégration future',
    },
]

# =============================================================================
# 2. AUDITED TOPICS INVENTORY
# =============================================================================
TOPICS = [
    ('/master/joint_states', 'sensor_msgs/msg/JointState', '/master_teleop_node', '/surgisuture_episode_recorder; RViz2; /dashboard_ws_bridge (planifié)', '100 Hz', 'RELIABLE / KEEP_LAST(1) / VOLATILE', 'rad, rad/s', 'Positions cibles mappées issues du Master physique calibré (observation Master).', 'Implémenté et validé en exécution'),
    ('/forward_position_controller/commands', 'std_msgs/msg/Float64MultiArray', '/master_teleop_node', '/forward_position_controller', '100 Hz', 'RELIABLE / KEEP_LAST(1) / VOLATILE', 'rad', 'Consignes directes de position articulaire (6-DOF) vers le contrôleur Gazebo basse latence.', 'Implémenté et validé en exécution'),
    ('/joint_trajectory_controller/joint_trajectory', 'trajectory_msgs/msg/JointTrajectory', '/suturing_mission_controller; /master_teleop_node (mode optionnel)', '/joint_trajectory_controller', '20 Hz (mission) / 50–100 Hz (téléop alt.)', 'RELIABLE / KEEP_LAST(1 ou 10) / VOLATILE', 'rad, rad/s, s', 'Trajectoires articulaires interpolées pour la mission autonome 15 étapes.', 'Implémenté et validé en exécution'),
    ('/gripper_controller/joint_trajectory', 'trajectory_msgs/msg/JointTrajectory', '/suturing_mission_controller', '/gripper_controller; /surgisuture_episode_recorder', 'Événementiel (changement pince)', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'm', 'Commande d\'ouverture/fermeture des mors prismatiques du gripper (0.0008–0.0055 m).', 'Implémenté et validé en exécution'),
    ('/joint_states', 'sensor_msgs/msg/JointState', '/joint_state_broadcaster (Gazebo); /surgisuture_joint_state_publisher (GUI)', '/robot_state_publisher; /master_teleop_node; /suturing_mission_controller; /surgisuture_episode_recorder; /teleop_benchmark_node', '59–100 Hz (selon RTF)', 'RELIABLE / KEEP_LAST(1–20) / VOLATILE', 'rad, rad/s (bras); m (pince)', 'État articulaire RÉEL simulé du Slave Gazebo (ne pas confondre avec la commande).', 'Implémenté et validé en exécution'),
    ('/master_teleop/sync_telemetry', 'std_msgs/msg/String (JSON)', '/master_teleop_node', '/surgisuture_episode_recorder; /teleop_benchmark_node; /dashboard_ws_bridge (planifié)', '50 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'ADC, V, deg, rad, ms, ns', 'Télémétrie complète synchronisée : ADC bruts, tensions, angles bruts/filtrés, cibles, état Gazebo réel, erreurs de suivi, 4 horloges séparées, latence, RTF.', 'Implémenté et validé en exécution'),
    ('/master_teleop/diagnostics', 'std_msgs/msg/String (JSON)', '/master_teleop_node', 'CLI / opérateur', '2 Hz', 'RELIABLE / KEEP_LAST(5) / VOLATILE', 'Hz, ms, compteurs', 'Résumé lisible de l\'état du pont téléop (mode, port série, CRC, drops, RTF, mapping).', 'Implémenté et validé en exécution'),
    ('/clock', 'rosgraph_msgs/msg/Clock', '/ros_gz_bridge (ou /clock_bridge)', '/robot_state_publisher; /teleop_benchmark_node', '1000 Hz (pas DART 1 ms)', 'BEST_EFFORT / KEEP_LAST(1–10) / VOLATILE', 's, ns (temps simulation)', 'Horloge de simulation Gazebo Harmonic pontée depuis /clock Gazebo Transport.', 'Implémenté et validé en exécution'),
    ('/tf', 'tf2_msgs/msg/TFMessage', '/robot_state_publisher; /workstation_tf_broadcaster', '/surgisuture_episode_recorder; /needle_attachment_manager; RViz2', '20–100 Hz', 'RELIABLE / KEEP_LAST(100) / VOLATILE', 'm, quaternion', 'Transformations dynamiques des liens robot (base_link..tool0) et repères mobiles (needle_frame, suture_target_frame).', 'Implémenté et validé en exécution'),
    ('/tf_static', 'tf2_msgs/msg/TFMessage', '/robot_state_publisher; /workstation_tf_broadcaster', 'Tous les consommateurs TF2', 'Statique (latched)', 'RELIABLE / KEEP_LAST(1) / TRANSIENT_LOCAL', 'm, quaternion', 'Repères statiques de la station : gripper_link, needle_holder_frame, needle_grasp_frame, needle_reposition_frame, silicone_frame, incision_frame, needle_tip_frame.', 'Implémenté et validé en exécution'),
    ('/suturing/needle_pose', 'geometry_msgs/msg/PoseStamped', '/needle_attachment_manager', '/silicone_fem_cosim_node; /suturing_mission_controller; /surgisuture_episode_recorder; /contact_monitor', '20 Hz', 'RELIABLE / KEEP_LAST(10–20) / VOLATILE', 'm, quaternion (repère world)', 'Pose 6-DOF consolidée de l\'aiguille chirurgicale courbée (issue de Gazebo /model/surgical_needle/pose).', 'Implémenté et validé en exécution'),
    ('/suturing/needle_attached', 'std_msgs/msg/Bool', '/needle_attachment_manager', '/silicone_fem_cosim_node; /suturing_mission_controller; /workstation_tf_broadcaster', '20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'booléen', 'Indique si l\'aiguille est physiquement attachée au gripper link_6.', 'Implémenté et validé en exécution'),
    ('/suturing/needle_owner', 'std_msgs/msg/String (JSON)', '/needle_attachment_manager', '/suturing_mission_controller', '20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'JSON', 'Propriétaire courant de l\'aiguille (holder | gripper | reposition | free) et états DetachableJoint.', 'Implémenté et validé en exécution'),
    ('/suturing/target_points', 'surgisuture_interfaces/msg/SuturingPointPair', '/suture_target_publisher', '/workstation_tf_broadcaster; /surgisuture_episode_recorder', '2 Hz (latched)', 'RELIABLE / KEEP_LAST(1) / TRANSIENT_LOCAL', 'm, normale unitaire', 'Paire active de points entrée/sortie de suture et normale de surface silicone.', 'Implémenté et validé en exécution'),
    ('/suturing/target_markers', 'visualization_msgs/msg/MarkerArray', '/suture_target_publisher', 'RViz2', '2 Hz (latched)', 'RELIABLE / KEEP_LAST(1) / TRANSIENT_LOCAL', 'm, RGBA', 'Sphères verte/rouge (entrée/sortie) et ligne de trajectoire planifiée.', 'Implémenté et validé en exécution'),
    ('/cosim/reaction_wrench', 'geometry_msgs/msg/WrenchStamped', '/silicone_fem_cosim_node', '/surgisuture_episode_recorder', '25 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'N (force), N·m (couple)', 'Torseur de réaction 6 axes calculé par le solveur FEM 3D sur la pointe/corps de l\'aiguille.', 'Implémenté et validé en exécution'),
    ('/cosim/interaction_state', 'std_msgs/msg/String (JSON)', '/silicone_fem_cosim_node', '/surgisuture_episode_recorder', '25 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'mm, N, régime', 'Régime physique FEM (FREE_SPACE / INDENTATION / PENETRATION / EXIT), profondeur, déformation max, ouverture d\'incision.', 'Implémenté et validé en exécution'),
    ('/cosim/emergence_state', 'std_msgs/msg/String (JSON)', '/silicone_fem_cosim_node', '/suturing_mission_controller', '25 Hz', 'RELIABLE / KEEP_LAST(10–20) / VOLATILE', 'mm, bool', 'Détection d\'émergence de la pointe, longueur d\'arc émergée/immergée et faisabilité de re-saisie.', 'Implémenté et validé en exécution'),
    ('/cosim/gz/tissue_support_state', 'std_msgs/msg/String (JSON)', '/silicone_fem_cosim_node', '/ros_gz_bridge -> plugin C++ Gazebo SiliconeTissueSupportSystem (1 kHz)', '25 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'N/m, m, bool', 'Couplage bidirectionnel FEM -> Gazebo activant le support viscoélastique du canal tissulaire à 1 kHz.', 'Implémenté et validé en exécution'),
    ('/cosim/deformed_silicone_mesh', 'visualization_msgs/msg/Marker', '/silicone_fem_cosim_node', 'RViz2', '25 Hz', 'RELIABLE / KEEP_LAST(5) / VOLATILE', 'm, RGB', 'Maillage de surface triangulé déformé en temps réel (TRIANGLE_LIST) coloré par champ de déplacement.', 'Implémenté et validé en exécution'),
    ('/cosim/reaction_force_marker', 'visualization_msgs/msg/Marker', '/silicone_fem_cosim_node', 'RViz2', '25 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'm, N', 'Flèche vectorielle 3D représentant la force de réaction FEM.', 'Implémenté et validé en exécution'),
    ('/suturing/contact_state', 'std_msgs/msg/String (JSON)', '/silicone_fem_cosim_node (ou /contact_monitor)', '/suturing_mission_controller; /surgisuture_mission_fsm; /surgisuture_episode_recorder', '25 Hz (FEM) / 20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'mm, bool', 'État de contact aiguille–silicone et distance signée à la surface déformée.', 'Implémenté et validé en exécution'),
    ('/suturing/mission_status', 'std_msgs/msg/String (JSON)', '/suturing_mission_controller', 'Opérateur / Dashboard (planifié)', '20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'JSON', 'Avancement de la mission 15 étapes, sous-état courant, paire active et diagnostics d\'erreur.', 'Implémenté et validé en exécution'),
    ('/suturing/regrasping_telemetry', 'std_msgs/msg/String (JSON)', '/suturing_mission_controller', 'Analyse / validation', 'Événementiel / 20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'mm, deg, bool', 'Télémétrie dédiée aux 12 sous-états de relâchement physique et re-saisie dynamique.', 'Implémenté et validé en exécution'),
    ('/suturing/fsm/state', 'std_msgs/msg/String (JSON)', '/suturing_mission_controller; /surgisuture_mission_fsm', '/surgisuture_episode_recorder', '5–20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'JSON', 'État courant de la machine à états (ID, nom, statut d\'arrêt, approbation).', 'Implémenté et validé en exécution'),
    ('/suturing/fsm/episode_event', 'std_msgs/msg/String (JSON)', '/suturing_mission_controller; /surgisuture_mission_fsm', '/surgisuture_episode_recorder', 'Événementiel (transitions)', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'JSON', 'Frontières d\'épisodes et étiquettes succès/échec pour segmentation du dataset Behavior Learning.', 'Implémenté et validé en exécution'),
    ('/learning/recorder_status', 'std_msgs/msg/String (JSON)', '/surgisuture_episode_recorder', 'Opérateur / supervision', '20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'JSON', 'Statut d\'enregistrement courant, identifiant d\'épisode et nombre de trames capturées.', 'Implémenté et validé en exécution'),
    ('/suturing/gz/needle/attach; detach; attach_state (et holder / reposition)', 'std_msgs/msg/Empty; std_msgs/msg/String', '/needle_attachment_manager <-> /ros_gz_bridge', '/ros_gz_bridge <-> /needle_attachment_manager', 'Événementiel / 20 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'vide / chaîne', 'Commandes et retours d\'état des 3 plugins Gazebo Harmonic DetachableJoint.', 'Implémenté et validé en exécution'),
    ('/suturing/gz/needle/pose; /suturing/gz/needle/contact; /suturing/gz/silicone/contact', 'geometry_msgs/msg/PoseStamped; ros_gz_interfaces/msg/Contacts', '/ros_gz_bridge', '/needle_attachment_manager; /contact_monitor', '20–100 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'm, quaternion, contacts', 'Vérité terrain Gazebo de la pose aiguille et des contacts rigides.', 'Implémenté et validé en exécution'),
    ('/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', '/system_diagnostics_node', 'diagnostic_aggregator / opérateur', '1 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'MiB, GiB, °C', 'Santé matérielle du Jetson Orin Nano (RAM, disque, charge CPU, températures).', 'Implémenté et validé par tests unitaires'),
    ('/safety/heartbeat', 'surgisuture_interfaces/msg/SafetyState', '/system_diagnostics_node', 'Superviseur sécurité (planifié)', '1 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'enum, bool', 'État de sécurité global (démarre toujours en MODE_DISARMED).', 'Implémenté et validé par tests unitaires'),
    ('/hardware/esp32_master/raw_adc; /hardware/esp32_master/status', 'std_msgs/msg/Int32; surgisuture_interfaces/msg/HardwareStatus', '/esp32_master_bridge', '/master_slave_teleop_node', '50 Hz / 10 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'comptes ADC (0–4095), Hz, ms', 'Canal mono-axe couche C pour banc d\'essai matériel ESP32 Master (GPIO25).', 'Implémenté (banc test matériel)'),
    ('/comm_test/target_angle; /teleop/joint_feedback; /hardware/esp32_slave/status; /hardware/joint_feedback', 'std_msgs/msg/Float64; JointFeedbackState; HardwareStatus', '/master_slave_teleop_node; /esp32_comm_test_bridge', '/esp32_comm_test_bridge; /surgisuture_episode_recorder', '20–50 Hz', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'rad, statuts', 'Chaîne de test isolée Master -> Slave physique (1 servo GPIO12, futur matériel).', 'Implémenté (banc test matériel futur)'),
    ('/camera/image_raw', 'sensor_msgs/msg/Image', 'Driver caméra C920 / MaixSense (planifié)', '/surgisuture_episode_recorder; /surgisuture_vision_node (planifié)', 'À définir (20–30 Hz)', 'BEST_EFFORT / KEEP_LAST(5) / VOLATILE', 'pixels RGB', 'Flux image caméra pour segmentation d\'incision et enregistrement visuel.', 'Abonné implémenté; producteur planifié'),
    ('/suturing/collision_alarm', 'std_msgs/msg/Bool', 'Superviseur collision externe (planifié)', '/surgisuture_mission_fsm; /surgisuture_episode_recorder', 'Événementiel', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'booléen', 'Alarme de collision déclenchant l\'arrêt et la transition vers 19_ERROR_RECOVERY.', 'Abonné implémenté; producteur planifié'),
    ('/hardware/pca9685/pwm_commands', 'std_msgs/msg/Int32MultiArray', 'Driver Slave ESP32/PCA9685 (futur)', '/surgisuture_episode_recorder', 'Futur (50 Hz)', 'RELIABLE / KEEP_LAST(10) / VOLATILE', 'µs PWM (600–2400)', 'Largeurs d\'impulsion PWM commandées aux servos MG996R du futur Slave physique.', 'Planifié pour intégration future'),
]

# =============================================================================
# 3. AUDITED SERVICES INVENTORY
# =============================================================================
SERVICES = [
    ('/calibrate_master_zero', 'std_srvs/srv/Trigger', '/master_teleop_node', 'Opérateur CLI / Dashboard (futur)', 'Vide (Trigger.Request)', 'bool success; string message', 'Envoie C à l\'ESP32, vérifie l\'immobilité sur 0,5 s (ptp < 50 mV) et enregistre zeroVolts[6] en NVS.', 'Implémenté et validé en exécution'),
    ('/teleop/arm', 'std_srvs/srv/Trigger', '/master_teleop_node', 'Opérateur CLI / Dashboard (futur)', 'Vide', 'bool success; string message', 'Vérifie calibration NVS, fraîcheur série, feedback Gazebo et proximité HOME puis passe en mode TELEOPERATION avec rampe douce.', 'Implémenté et validé en exécution'),
    ('/teleop/disarm', 'std_srvs/srv/Trigger', '/master_teleop_node', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Coupe immédiatement l\'envoi de consignes vers Gazebo et passe en mode DISARMED.', 'Implémenté et validé en exécution'),
    ('/teleop/pause', 'std_srvs/srv/Trigger', '/master_teleop_node', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Suspend la téléopération en maintenant la dernière pose sûre (mode PAUSED).', 'Implémenté et validé en exécution'),
    ('/teleop/resume', 'std_srvs/srv/Trigger', '/master_teleop_node', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Relance les pré-vérifications d\'armement et reprend TELEOPERATION avec rampe douce.', 'Implémenté et validé en exécution'),
    ('/suturing/needle/attach', 'std_srvs/srv/SetBool', '/needle_attachment_manager', '/suturing_mission_controller; /surgisuture_mission_fsm', 'bool data (true=attacher au gripper, false=détacher)', 'bool success; string message', 'Attachement ou détachement atomique de l\'aiguille sur link_6 (ordre sécurisé anti-chute).', 'Implémenté et validé en exécution'),
    ('/suturing/needle/release', 'std_srvs/srv/Trigger', '/needle_attachment_manager', '/suturing_mission_controller', 'Vide', 'bool success; string message', 'Relâche physiquement l\'aiguille dans le tissu silicone (propriétaire -> free, gravité et support FEM actifs).', 'Implémenté et validé en exécution'),
    ('/suturing/needle/handoff_to_holder', 'std_srvs/srv/Trigger', '/needle_attachment_manager', '/suturing_mission_controller', 'Vide', 'bool success; string message', 'Transfert atomique gripper -> support Zone B (attache Zone B avant détachement gripper).', 'Implémenté et validé en exécution'),
    ('/suturing/needle/handoff_to_reposition', 'std_srvs/srv/Trigger', '/needle_attachment_manager', '/suturing_mission_controller', 'Vide', 'bool success; string message', 'Transfert atomique gripper -> station de repositionnement Zone D.', 'Implémenté et validé en exécution'),
    ('/suturing/mission/abort', 'std_srvs/srv/Trigger', '/suturing_mission_controller', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Interruption d\'urgence de la séquence de suture 15 étapes et mise en arrêt sûr.', 'Implémenté et validé en exécution'),
    ('/cosim/reset_fem', 'std_srvs/srv/Trigger', '/silicone_fem_cosim_node', 'Opérateur / scripts de test', 'Vide', 'bool success; string message', 'Réinitialise les champs de déplacement, puncture et historique de contact du solveur FEM 3D.', 'Implémenté et validé en exécution'),
    ('/learning/start_episode', 'std_srvs/srv/Trigger', '/surgisuture_episode_recorder', 'Opérateur / FSM', 'Vide', 'bool success; string message', 'Clôture l\'épisode actif (le cas échéant) et démarre un nouvel enregistrement segmenté.', 'Implémenté et validé en exécution'),
    ('/learning/stop_episode', 'std_srvs/srv/Trigger', '/surgisuture_episode_recorder', 'Opérateur / FSM', 'Vide', 'bool success; string message', 'Finalise l\'épisode courant et écrit trajectory.jsonl, episode_arrays.npz et metadata.json.', 'Implémenté et validé en exécution'),
    ('/suturing/fsm/step_trigger', 'std_srvs/srv/Trigger', '/surgisuture_mission_fsm', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Déclenche manuellement une transition contrôlée dans la FSM à 20 états.', 'Implémenté et validé par tests unitaires'),
    ('/suturing/fsm/operator_approve', 'std_srvs/srv/Trigger', '/surgisuture_mission_fsm', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Enregistre l\'approbation humaine requise avant l\'état 11_SUTURE_PAIR.', 'Implémenté et validé par tests unitaires'),
    ('/suturing/fsm/operator_abort', 'std_srvs/srv/Trigger', '/surgisuture_mission_fsm', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Arrête immédiatement la FSM et force la transition vers 19_ERROR_RECOVERY.', 'Implémenté et validé par tests unitaires'),
    ('/suturing/fsm/recover', 'std_srvs/srv/Trigger', '/surgisuture_mission_fsm', 'Opérateur CLI', 'Vide', 'bool success; string message', 'Autorise la reprise supervisée depuis 19_ERROR_RECOVERY vers 01_GO_HOME.', 'Implémenté et validé par tests unitaires'),
    ('/comm_test/set_arm_state', 'surgisuture_interfaces/srv/SetArmState', '/esp32_comm_test_bridge', 'Opérateur CLI (banc matériel)', 'bool arm; bool operator_confirmed', 'bool success; string message; bool servos_armed', 'Armement/désarmement sécurisé du servo de test ESP32 Slave (double confirmation obligatoire).', 'Implémenté (banc test matériel futur)'),
    ('/comm_test/trigger_estop', 'surgisuture_interfaces/srv/TriggerEStop', '/esp32_comm_test_bridge', 'Opérateur CLI (banc matériel)', 'bool engage; string reason', 'bool success; string message; uint8 current_mode', 'Verrouille ou libère l\'arrêt d\'urgence logiciel sur le pont de test matériel.', 'Implémenté (banc test matériel futur)'),
    ('/controller_manager/list_controllers; switch_controller; list_hardware_interfaces', 'controller_manager_msgs/srv/*', '/controller_manager', 'spawner / opérateur CLI', 'Standard ros2_control', 'Liste/statut contrôleurs et interfaces', 'Introspection et bascule à chaud entre forward_position_controller et joint_trajectory_controller.', 'Implémenté et validé en exécution'),
]

# =============================================================================
# 4. AUDITED ACTIONS INVENTORY
# =============================================================================
ACTIONS = [
    ('/joint_trajectory_controller/follow_joint_trajectory', 'control_msgs/action/FollowJointTrajectory', '/joint_trajectory_controller (ros2_control)', 'Optionnel (client mission utilise le topic direct)', 'JointTrajectory trajectory + tolérances', 'positions/vitesses désirées, réelles et erreurs', 'error_code + error_string', 'Serveur d\'action standard ros2_control pour le bras 6-DOF.', 'Implémenté et validé en exécution'),
    ('/gripper_controller/follow_joint_trajectory', 'control_msgs/action/FollowJointTrajectory', '/gripper_controller (ros2_control)', 'Optionnel (client mission utilise le topic direct)', 'JointTrajectory (2 doigts prismatiques)', 'positions/erreurs des doigts', 'error_code + error_string', 'Serveur d\'action standard ros2_control pour la pince chirurgicale.', 'Implémenté et validé en exécution'),
    ('/suturing/execute_step (nom cible à confirmer)', 'surgisuture_interfaces/action/ExecuteSuturingStep', 'Non implémenté (prévu dans surgisuture_mission)', 'Non implémenté (superviseur / Dashboard futur)', 'uint32 step_id; SuturingPointPair target_pair; bool require_operator_confirmation', 'string current_phase; float32 progress_ratio', 'bool success; string message', 'Interface d\'action custom compilée dans surgisuture_interfaces pour l\'exécution supervisée d\'une étape de suture.', 'Interface implémentée; serveur/client planifiés'),
]

def write_csv(path: str, fieldnames: list[str], rows: list[dict]) -> None:
    with open(path, 'w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in rows:
            w.writerow(r)

write_csv(
    os.path.join(DOCS_DIR, 'nodes_inventory.csv'),
    ['node_name', 'package', 'language', 'source_file', 'function', 'subscribers', 'publishers', 'services', 'actions', 'frequency_hz', 'status'],
    NODES,
)

write_csv(
    os.path.join(DOCS_DIR, 'topics_inventory.csv'),
    ['topic_name', 'message_type', 'publisher', 'subscriber', 'frequency', 'qos', 'unit', 'description', 'status'],
    [dict(zip(['topic_name', 'message_type', 'publisher', 'subscriber', 'frequency', 'qos', 'unit', 'description', 'status'], t)) for t in TOPICS],
)

write_csv(
    os.path.join(DOCS_DIR, 'services_inventory.csv'),
    ['service_name', 'service_type', 'server_node', 'client_node', 'request', 'response', 'function', 'status'],
    [dict(zip(['service_name', 'service_type', 'server_node', 'client_node', 'request', 'response', 'function', 'status'], s)) for s in SERVICES],
)

write_csv(
    os.path.join(DOCS_DIR, 'actions_inventory.csv'),
    ['action_name', 'action_type', 'action_server', 'action_client', 'goal', 'feedback', 'result', 'description', 'status'],
    [dict(zip(['action_name', 'action_type', 'action_server', 'action_client', 'goal', 'feedback', 'result', 'description', 'status'], a)) for a in ACTIONS],
)

# =============================================================================
# 5. INTERFACES INVENTORY JSON (verbatim extracted from surgisuture_interfaces)
# =============================================================================
interfaces_json = {'package': 'surgisuture_interfaces', 'msg': {}, 'srv': {}, 'action': {}}
for kind in ('msg', 'srv', 'action'):
    for fp in sorted(glob.glob(f'{WS}/src/surgisuture_interfaces/{kind}/*.{kind}')):
        iname = os.path.splitext(os.path.basename(fp))[0]
        with open(fp, 'r', encoding='utf-8') as f:
            raw = f.read().strip()
        interfaces_json[kind][iname] = {
            'full_type': f'surgisuture_interfaces/{kind}/{iname}',
            'source_file': os.path.relpath(fp, WS),
            'definition': raw,
        }

with open(os.path.join(DOCS_DIR, 'interfaces_inventory.json'), 'w', encoding='utf-8') as f:
    json.dump(interfaces_json, f, indent=2, ensure_ascii=False)

# =============================================================================
# 6. DASHBOARD DATA CONTRACT JSON (Proposed 20 Hz WebSocket contract, Ch. 13)
# =============================================================================
dashboard_contract = {
    'contract_version': '1.0.0-proposed',
    'status': 'PROPOSED_TO_AGREE_WITH_DASHBOARD_DEVELOPER',
    'master_arm_role': 'INTERMEDIATE_DEMONSTRATION_COLLECTION_STAGE_FOR_BEHAVIOR_LEARNING',
    'supported_architecture_modes': [
        'HARDWARE_MASTER_TO_VIRTUAL_SLAVE (phase actuelle de collecte Behavior Learning)',
        'AUTONOMOUS_BEHAVIOR_LEARNING_SUPERVISED (phase cible sans bras Master en boucle d execution)',
    ],
    'transport': {
        'protocol': 'WebSocket (RFC 6455, JSON text frames)',
        'proposed_endpoint': 'ws://<JETSON_IP>:8765/ws/surgisuture/telemetry',
        'proposed_update_rate_hz': 20,
        'rate_note': '20 Hz est une fréquence initiale proposée (non mesurée), découplée de la boucle temps réel 100 Hz.',
        'server_role': 'Jetson ROS 2 Subscriber Bridge (serveur WebSocket lecture seule par défaut)',
        'client_role': 'External Web Dashboard & Web Digital Twin',
        'authentication': 'À définir (ex. Bearer token ou réseau local isolé)',
    },
    'source_ros2_topics': {
        'master_positions': '/master/joint_states',
        'slave_target_and_telemetry': '/master_teleop/sync_telemetry',
        'slave_actual_gazebo': '/joint_states',
        'tcp_pose': '/tf (base_link -> tool0)',
        'mission_status': '/suturing/mission_status',
        'fem_interaction': '/cosim/interaction_state',
        'safety_state': '/safety/heartbeat',
    },
    'example_message': {
        'message_type': 'robot_telemetry_frame',
        'source': 'surgisuture_ros2_jetson_bridge',
        'architecture_mode': 'HARDWARE_MASTER_TO_VIRTUAL_SLAVE',
        'sequence_number': 43901,
        'timestamp': {
            'wall_time_ns': 1796999450123456000,
            'ros_time_ns': 1796999450123456000,
            'gazebo_sim_time_ns': 438912000000,
            'esp32_local_us': 439012340,
        },
        'angular_unit': 'rad',
        'joint_names': ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
        'joint_positions': {
            'master_calibrated_rad': [-0.1112, 0.9233, -1.3905, 0.0, -0.7081, -1.9727],
            'slave_target_rad': [-0.1112, 0.9233, -0.1803, 0.0, -0.7081, -1.5708],
            'slave_actual_gazebo_rad': [-0.1126, 0.9238, -0.1791, 0.0, -0.7042, -1.5708],
            'slave_actual_vel_rad_s': [0.001, -0.002, 0.001, 0.0, 0.0, 0.0],
            'tracking_error_rad': [0.0014, -0.0005, -0.0012, 0.0, -0.0039, 0.0],
        },
        'tcp_pose_base_link': {
            'position_m': [0.3421, -0.0310, 0.1485],
            'orientation_xyzw': [0.0, 0.7071, 0.0, 0.7071],
        },
        'system_status': {
            'teleop_mode': 'TELEOPERATION',
            'calibration_valid': True,
            'clamped_joints': [False, False, False, False, False, True],
            'gazebo_rtf': 0.9684,
            'sw_comm_latency_ms': 7.471,
        },
        'data_valid': True,
        'connection_status': {
            'esp32_master_connected': True,
            'gazebo_sim_connected': True,
            'fem_cosim_active': False,
        },
    },
}

with open(os.path.join(DOCS_DIR, 'dashboard_data_contract.json'), 'w', encoding='utf-8') as f:
    json.dump(dashboard_contract, f, indent=2, ensure_ascii=False)

print(f'Generated inventories in {DOCS_DIR}:')
print(f'  nodes={len(NODES)}, topics={len(TOPICS)}, services={len(SERVICES)}, actions={len(ACTIONS)}')
