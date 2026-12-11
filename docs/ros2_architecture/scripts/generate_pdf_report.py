#!/usr/bin/env python3
"""Generate the official SURGISUTURE AI ROS 2 Software Architecture PDF Report (v1.0).

Produces:
  - docs/ros2_architecture/SURGISUTURE_AI_ROS2_Architecture_v1.0.html (editable source)
  - docs/ros2_architecture/SURGISUTURE_AI_ROS2_Architecture_v1.0.pdf  (vector A4 PDF)

Uses a deterministic 2-pass WeasyPrint build so Table of Contents page numbers are
100% exact, embeds SVG diagrams via native vector <img> at full crisp width, and places
wide inventory tables & computation graph on clean A4 landscape pages.
"""

from __future__ import annotations

import csv
from datetime import date
import html
import json
import os
import re
import weasyprint

WS = '/home/team/surgisuture_ws'
DOCS_DIR = os.path.join(WS, 'docs', 'ros2_architecture')
HTML_OUT = os.path.join(DOCS_DIR, 'SURGISUTURE_AI_ROS2_Architecture_v1.0.html')
PDF_OUT = os.path.join(DOCS_DIR, 'SURGISUTURE_AI_ROS2_Architecture_v1.0.pdf')


def esc(s: str) -> str:
    return html.escape(str(s))


def compact_json(obj) -> str:
    """Pretty-print JSON while keeping short scalar arrays compact on one line."""
    raw = json.dumps(obj, indent=2, ensure_ascii=False)
    # Collapse simple arrays of numbers/bools/short strings onto one line
    return re.sub(
        r'\[\s+([^\[\]\{\}]+?)\s+\]',
        lambda m: '[' + ', '.join(x.strip() for x in m.group(1).split(',')) + ']',
        raw,
    )


def load_csv(name: str) -> list[dict]:
    with open(os.path.join(DOCS_DIR, name), 'r', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def load_json(name: str) -> dict:
    with open(os.path.join(DOCS_DIR, name), 'r', encoding='utf-8') as f:
        return json.load(f)


def status_badge(status: str) -> str:
    low = status.lower()
    if 'validé en exécution' in low:
        cls = 'badge-ok'
    elif 'tests unitaires' in low or 'banc test' in low:
        cls = 'badge-teal'
    elif 'planifié' in low or 'futur' in low or 'non validé' in low:
        cls = 'badge-plan'
    else:
        cls = 'badge-grey'
    return f'<span class="badge {cls}">{esc(status)}</span>'


def fig_block(svg_file: str, fig_num: int, caption: str, max_h_mm: int = 120) -> str:
    # WeasyPrint embeds <img src="diagrams/..."> as native vector PDF graphics at crisp full width!
    return (
        f'<figure class="fig-box">'
        f'<img class="vec-fig" src="diagrams/{esc(svg_file)}" style="max-height:{max_h_mm}mm;" alt="{esc(caption)}"/>'
        f'<figcaption><strong>Figure {fig_num}</strong> — {esc(caption)}</figcaption>'
        f'</figure>'
    )


def make_table(
    headers: list[str],
    rows: list[list[str]],
    table_num: int,
    caption: str,
    col_widths: list[str] | None = None,
    small: bool = False,
) -> str:
    cls = 'data-table small-table' if small else 'data-table'
    colgroup = ''
    if col_widths:
        colgroup = '<colgroup>' + ''.join(f'<col style="width:{w};"/>' for w in col_widths) + '</colgroup>'
    thead = '<thead><tr>' + ''.join(f'<th>{h}</th>' for h in headers) + '</tr></thead>'
    tbody_rows = ['<tr>' + ''.join(f'<td>{c}</td>' for c in r) + '</tr>' for r in rows]
    tbody = '<tbody>' + '\n'.join(tbody_rows) + '</tbody>'
    return (
        f'<div class="table-wrap">'
        f'<div class="table-caption"><strong>Tableau {table_num}</strong> — {esc(caption)}</div>'
        f'<table class="{cls}">{colgroup}{thead}{tbody}</table>'
        f'</div>'
    )


TOC_ITEMS = [
    ('ch1', 'Chapitre 1 — Résumé Exécutif'),
    ('ch2', 'Chapitre 2 — Architecture Globale du Système'),
    ('ch3', 'Chapitre 3 — Architecture du Workspace ROS 2'),
    ('ch4', 'Chapitre 4 — Architecture des Nœuds ROS 2'),
    ('ch5', 'Chapitre 5 — Architecture des Topics ROS 2'),
    ('ch6', 'Chapitre 6 — Architecture des Services ROS 2'),
    ('ch7', 'Chapitre 7 — Architecture des Actions ROS 2'),
    ('ch8', 'Chapitre 8 — Interfaces ROS 2 Personnalisées'),
    ('ch9', 'Chapitre 9 — Protocoles de Communication'),
    ('ch10', 'Chapitre 10 — Téléopération Master–Slave'),
    ('ch11', 'Chapitre 11 — Co-Simulation Gazebo et FEM 3D'),
    ('ch12', 'Chapitre 12 — Machine à États de la Mission'),
    ('ch13', 'Chapitre 13 — Intégration Dashboard Externe et Digital Twin Web'),
    ('ch14', 'Chapitre 14 — Behavior Learning et Architecture du Dataset'),
    ('ch15', 'Chapitre 15 — QoS, Latence et Synchronisation'),
    ('ch16', 'Chapitre 16 — Sécurité et Gestion des Erreurs'),
    ('ch17', 'Chapitre 17 — Architecture Actuelle vs Architecture Future'),
    ('ch18', 'Chapitre 18 — Validation et Travaux Restants'),
    ('app', 'Annexes Techniques (Commandes, Glossaire et Sources)'),
]


def build_html(toc_pages: dict[str, int] | None = None) -> str:
    nodes = load_csv('nodes_inventory.csv')
    topics = load_csv('topics_inventory.csv')
    services = load_csv('services_inventory.csv')
    actions = load_csv('actions_inventory.csv')
    ifaces = load_json('interfaces_inventory.json')
    dash = load_json('dashboard_data_contract.json')
    today_str = date.today().strftime('%d/%m/%Y')
    toc_pages = toc_pages or {}

    pkg_rows = [
        ['<code>surgisuture_interfaces</code>', 'CMake (IDL)', 'Définitions custom : 5 <code>.msg</code>, 2 <code>.srv</code>, 1 <code>.action</code>.', '<code>rosidl_default_generators</code>, <code>std_msgs</code>, <code>geometry_msgs</code>', status_badge('Implémenté et validé en exécution')],
        ['<code>surgisuture_description</code>', 'CMake / Xacro / Py', 'URDF/Xacro issu du STEP CAD, maillages STL visuels/collision, GUI RViz.', '<code>xacro</code>, <code>robot_state_publisher</code>', status_badge('Implémenté et validé en exécution')],
        ['<code>surgisuture_simulation</code>', 'CMake / Py / C++', 'Monde Gazebo Harmonic, <code>gz_ros2_control</code>, contrôleur 15 étapes, FEM 3D, plugin C++ 1 kHz.', '<code>ros_gz_sim</code>, <code>ros_gz_bridge</code>, <code>surgisuture_description</code>, <code>surgisuture_interfaces</code>', status_badge('Implémenté et validé en exécution')],
        ['<code>surgisuture_teleop</code>', 'Python', 'Pont série 100 Hz (<code>master_teleop_node</code>), modes sûrs, calibration, benchmark.', '<code>rclpy</code>, <code>pyserial</code>, <code>surgisuture_interfaces</code>, <code>surgisuture_simulation</code>', status_badge('Implémenté et validé en exécution')],
        ['<code>surgisuture_learning</code>', 'Python', 'Enregistreur synchronisé 20 Hz (<code>episode_recorder_node</code>) format LeRobot v2.', '<code>rclpy</code>, <code>tf2_ros</code>, <code>numpy</code>, <code>surgisuture_interfaces</code>', status_badge('Implémenté et validé en exécution')],
        ['<code>surgisuture_mission</code>', 'Python', 'Machine à états supervisée 20 états (<code>mission_fsm_node</code>, YAML).', '<code>rclpy</code>, <code>std_srvs</code>, <code>surgisuture_interfaces</code>', status_badge('Implémenté et validé par tests unitaires')],
        ['<code>surgisuture_control</code>', 'C++', 'Bibliothèque déterministe <code>JointSafetyGuard</code> (armement, E-Stop, bornes).', '<code>ament_cmake</code>, <code>gtest</code>', status_badge('Implémenté et validé par tests unitaires')],
        ['<code>surgisuture_hardware</code>', 'C++', 'Transport série POSIX + CRC16-CCITT, drivers couche C (banc test matériel).', '<code>rclcpp</code>, <code>surgisuture_interfaces</code>', status_badge('Implémenté (banc test matériel)')],
        ['<code>surgisuture_bringup</code>', 'Python', 'Launch système, <code>system_diagnostics_node</code> (RAM/CPU/temp Jetson) & heartbeat.', '<code>rclpy</code>, <code>diagnostic_msgs</code>, <code>surgisuture_interfaces</code>', status_badge('Implémenté et validé par tests unitaires')],
        ['<code>surgisuture_vision</code>', 'Python', 'Squelette Vision AI (segmentation incision & détection aiguille caméra).', '<code>rclpy</code>, <code>sensor_msgs</code>', status_badge('Planifié pour intégration future')],
        ['<code>surgisuture_moveit</code>', 'CMake', 'Squelette MoveIt 2 (groupes cinématiques, SRDF, planification).', '<code>surgisuture_description</code>', status_badge('Planifié pour intégration future')],
    ]

    node_rows = [
        [
            f'<code>{esc(n["node_name"])}</code>',
            f'<code>{esc(n["package"])}</code>',
            esc(n['function']),
            f'<code>{esc(n["subscribers"])}</code>',
            f'<code>{esc(n["publishers"])}</code>',
            f'<code>{esc(n["services"])}</code>',
            f'<code>{esc(n["actions"])}</code>',
            status_badge(n['status']),
        ]
        for n in nodes
    ]

    topic_rows = [
        [
            f'<code>{esc(t["topic_name"])}</code>',
            f'<code>{esc(t["message_type"])}</code>',
            esc(t['publisher']),
            esc(t['subscriber']),
            esc(t['frequency']),
            f'<code>{esc(t["qos"])}</code>',
            esc(t['unit']),
            esc(t['description']),
            status_badge(t['status']),
        ]
        for t in topics
    ]

    srv_rows = [
        [
            f'<code>{esc(s["service_name"])}</code>',
            f'<code>{esc(s["service_type"])}</code>',
            f'<code>{esc(s["server_node"])}</code>',
            esc(s['client_node']),
            esc(s['request']),
            esc(s['response']),
            esc(s['function']),
            status_badge(s['status']),
        ]
        for s in services
    ]

    act_rows = [
        [
            f'<code>{esc(a["action_name"])}</code>',
            f'<code>{esc(a["action_type"])}</code>',
            esc(a['action_server']),
            esc(a['action_client']),
            esc(a['goal']),
            esc(a['feedback']),
            esc(a['result']),
            status_badge(a['status']),
        ]
        for a in actions
    ]

    iface_meta = {
        'HardwareStatus': {
            'use': 'Publié par /esp32_master_bridge et /esp32_comm_test_bridge (10 Hz) pour superviser la santé matérielle, les erreurs CRC et le watchdog.',
            'fields': [
                ('header', 'std_msgs/Header', 's, ns', 'Horodatage ROS 2 et repère'),
                ('device_id / role / state', 'string / uint8 / uint8', 'enum', 'Identifiant carte, rôle Master/Slave et état (0..5)'),
                ('servos_armed / watchdog_triggered', 'bool', '—', 'Armement effectif et déclenchement watchdog'),
                ('last_sequence_id / dropped_frames / crc_errors', 'uint32', 'compteurs', 'Qualité de liaison et intégrité de trame'),
                ('round_trip_ms / update_rate_hz / status_message', 'float32 / string', 'ms / Hz', 'Latence, fréquence mesurée et diagnostic opérateur'),
            ],
        },
        'JointFeedbackState': {
            'use': 'Publié par /master_slave_teleop_node et /esp32_comm_test_bridge ; consommé par /surgisuture_episode_recorder. Sépare commande ouverte et mesure physique.',
            'fields': [
                ('header / joint_names', 'Header / string[]', 's, ns', 'Horodatage ROS 2 et noms ordonnés des articulations'),
                ('master_measured_positions', 'float64[]', 'rad', 'Positions mesurées sur potentiomètres Master'),
                ('follower_commanded_positions', 'float64[]', 'rad', 'Positions cibles envoyées au Slave'),
                ('follower_estimated_positions', 'float64[]', 'rad', 'Estimation boucle ouverte bornée en vitesse/accélération'),
                ('follower_measured_positions', 'float64[]', 'rad', 'Mesure physique Slave (vide sans encodeur matériel)'),
                ('has_master_feedback / has_follower_physical_feedback', 'bool', '—', 'Indicateurs explicites de présence capteur'),
            ],
        },
        'SafetyState': {
            'use': 'Publié par /system_diagnostics_node sur /safety/heartbeat (1 Hz). Ne remplace jamais un arrêt d\'urgence matériel câblé.',
            'fields': [
                ('header / mode', 'Header / uint8', 'enum', 'Horodatage et mode global (DISARMED=0 .. ESTOP=5)'),
                ('software_estop_active / hardware_estop_active', 'bool', '—', 'Arrêts d\'urgence logiciel et matériel'),
                ('motion_permitted / calibration_valid', 'bool', '—', 'Autorisation de mouvement et validité calibration'),
                ('active_faults', 'string[]', '—', 'Liste des défauts actifs'),
            ],
        },
        'ServoCalibration': {
            'use': 'Structure de calibration par articulation pour la future intégration matérielle PCA9685 / MG996R.',
            'fields': [
                ('joint_name / pca9685_channel', 'string / uint8', '0–15', 'Nom URDF et canal PWM PCA9685 (futur)'),
                ('pwm_min_us / pwm_max_us / pwm_neutral_us', 'uint16', 'µs', 'Impulsions PWM bornées et neutre'),
                ('rad_min / rad_max / rad_offset / inverted', 'float64 / bool', 'rad', 'Bornes articulaires, offset et sens de rotation'),
                ('max_velocity_rad_s / max_acceleration_rad_s2', 'float64', 'rad/s, rad/s²', 'Contraintes cinématiques de sécurité'),
            ],
        },
        'SuturingPointPair': {
            'use': 'Publié en TRANSIENT_LOCAL par /suture_target_publisher sur /suturing/target_points ; consommé par /workstation_tf_broadcaster et /surgisuture_episode_recorder.',
            'fields': [
                ('header / pair_index', 'Header / uint32', 's, ns', 'Horodatage, repère et indice de paire (0, 1, ...)'),
                ('entry_point / exit_point', 'geometry_msgs/Point', 'm', 'Coordonnées 3D d\'entrée et de sortie sur le silicone'),
                ('surface_normal', 'geometry_msgs/Vector3', 'unitaire', 'Normale locale à la surface du silicone'),
                ('confidence / operator_approved', 'float32 / bool', '0..1', 'Confiance détection et validation humaine'),
            ],
        },
        'SetArmState': {
            'use': 'Service exposé par /esp32_comm_test_bridge (comm_test/set_arm_state) imposant une double confirmation opérateur avant armement.',
            'fields': [
                ('arm / operator_confirmed (Req)', 'bool', '—', 'Demande armement et confirmation humaine explicite'),
                ('success / servos_armed / message (Res)', 'bool / string', '—', 'Résultat, état effectif et diagnostic'),
            ],
        },
        'TriggerEStop': {
            'use': 'Service exposé par /esp32_comm_test_bridge (comm_test/trigger_estop) gérant le verrouillage E-Stop logiciel.',
            'fields': [
                ('engage / reason (Req)', 'bool / string', '—', 'Verrouillage ou libération E-Stop et motif'),
                ('success / current_mode / message (Res)', 'bool / uint8 / string', 'enum', 'Confirmation, mode résultant et diagnostic'),
            ],
        },
        'ExecuteSuturingStep': {
            'use': 'Action compilée dans surgisuture_interfaces pour l\'orchestration supervisée future (serveur/client non encore implémentés).',
            'fields': [
                ('step_id / target_pair / require_operator_confirmation (Goal)', 'uint32 / SuturingPointPair / bool', 'm', 'Paramètres de l\'étape supervisée'),
                ('current_phase / progress_ratio (Feedback)', 'string / float32', '0..1', 'Phase courante et avancement temps réel'),
                ('success / message (Result)', 'bool / string', '—', 'Bilan final d\'exécution'),
            ],
        },
    }

    iface_blocks = []
    t_idx = 6
    for kind, sec, label in (('msg', '8.1', 'Messages personnalisés (.msg)'), ('srv', '8.2', 'Services personnalisés (.srv)'), ('action', '8.3', 'Actions personnalisées (.action)')):
        iface_blocks.append(f'<h2>{sec} {label}</h2>')
        for iname, idata in ifaces[kind].items():
            meta = iface_meta[iname]
            f_rows = [[f'<code>{esc(a)}</code>', f'<code>{esc(b)}</code>', esc(c), esc(d)] for a, b, c, d in meta['fields']]
            # Compact code definition (strip leading comment lines to keep crisp & fit 2 cards per page)
            clean_def = '\n'.join(l for l in idata['definition'].splitlines() if not l.strip().startswith('#') and l.strip())
            iface_blocks.append(
                f'<div class="iface-card">'
                f'<h4><code>{esc(idata["full_type"])}</code> <span class="muted">({esc(idata["source_file"])})</span></h4>'
                f'<p style="margin-bottom:1.2mm;">{esc(meta["use"])}</p>'
                f'<div class="iface-split">'
                f'<div class="iface-code"><pre class="code-block" style="margin:0;">{esc(clean_def)}</pre></div>'
                f'<div class="iface-tbl">'
                + make_table(['Champ', 'Type', 'Unité', 'Description'], f_rows, t_idx, f'Champs de {idata["full_type"]}', ['28%', '22%', '11%', '39%'], small=True)
                + '</div></div></div>'
            )
            t_idx += 1

    mission_rows = [
        ['01', 'GO_HOME (01_GO_HOME)', 'Système initialisé, contrôleurs actifs', 'Rejoint HOME Zone A (pince ouverte 5,5 mm)', 'Erreur articulaire < 0,02 rad', 'Timeout / collision', status_badge('Implémenté et validé en exécution')],
        ['02–03', 'APPROACH_HOLDER / ALIGN_GRIPPER', 'À HOME, aiguille stable Zone B', 'Approche verticale Zone B puis alignement sur swage', 'Pose préhension IK < 2 mm', 'Collision / IK invalide', status_badge('Implémenté et validé en exécution')],
        ['04–05', 'GRASP_NEEDLE / VERIFY_GRASP', 'Aligné en Zone B', 'Fermeture pince (0,8 mm) + /suturing/needle/attach', 'owner == gripper confirmé', 'Échec attachement', status_badge('Implémenté et validé en exécution')],
        ['06–08', 'RETRACT / APPROACH_SILICONE / ALIGN_PAIR', 'Aiguille saisie en sécurité', 'Extraction > 40 mm, transfert Zone C, alignement Paire 0', 'Pointe au-dessus entrée', 'Perte prise / collision', status_badge('Implémenté et validé en exécution')],
        ['09', 'EXECUTE_FIRST_SUTURE_PAIR (12 sous-états)', 'Aligné Paire 0, FEM actif', 'Insertion → Rotation → Émergence FEM (≥5,5 mm) → Relâchement (support 1 kHz) → Retrait → Planif IK → Re-saisie nouveau T_ee_ndl → Extraction', 'Arc extrait ≥ 1,5 mm au-dessus surface déformée', 'Dérive >4,5 mm / rot >12° / timeout', status_badge('Implémenté et validé en exécution')],
        ['10–12', 'VERIFY_RESULT / REPOSITION / VERIFY_NEW_GRASP', 'Paire 0 extraite', 'Vérification FEM, dépôt/repositionnement Zone D, re-saisie swage', 'Nouvelle prise vérifiée', 'Échec transfert Zone D', status_badge('Implémenté et validé en exécution')],
        ['13', 'EXECUTE_NEXT_SUTURE_PAIR (12 sous-états)', 'Aiguille repositionnée', 'Exécution complète des 12 sous-états sur Paire 1', 'Paire 1 extraite et vérifiée', 'Erreur FEM / abort', status_badge('Implémenté et validé en exécution')],
        ['14–15', 'DEPOSIT_NEEDLE / RETURN_HOME', 'Toutes paires terminées', 'Dépôt atomique Zone B (/handoff_to_holder) puis retour Zone A', 'owner == holder & HOME', 'Timeout / échec dépôt', status_badge('Implémenté et validé en exécution')],
        ['00,02,07,08,18,19', 'États supervisés FSM 20 états (surgisuture_mission)', 'Config mission_fsm.yaml', '00_INITIALIZATION, 02_DETECT_NEEDLE, 07_DETECT_INCISION, 08_GENERATE_TARGETS, 18_MISSION_COMPLETE, 19_ERROR_RECOVERY', 'Approbation / reprise supervisée', 'Alarme collision / abort', status_badge('Implémenté (FSM unitaires; vision planifiée)')],
    ]

    dash_agree_rows = [
        ['Protocole de transport', 'WebSocket (RFC 6455) sur TCP/IP', 'À confirmer avec le développeur Dashboard (alternative : rosbridge_suite)'],
        ['Adresse IP / Port / Endpoint', '<code>ws://&lt;JETSON_IP&gt;:8765/ws/surgisuture/telemetry</code>', 'À figer selon topologie réseau LAN et règles pare-feu'],
        ['Client / Serveur', 'Jetson = Serveur WebSocket (diffusion flux) ; Dashboard = Client Web', 'Permet plusieurs clients (Dashboard + Digital Twin) sans impacter ROS 2'],
        ['Schéma JSON & Unités', '<code>dashboard_data_contract.json</code> · Radians (<code>"rad"</code>) · ordre <code>joint_1..6</code>', 'Conversion degrés côté UI si souhaitée ; noms strictement URDF'],
        ['Fréquence de mise à jour', '<strong>20 Hz (proposition initiale — non mesurée)</strong>', 'Découplée de la boucle critique 100 Hz'],
        ['Authentification & Sécurité', 'Token Bearer ou LAN isolé ; lecture seule par défaut', 'Toute commande distante (/teleop/pause) requiert politique sécurité dédiée'],
    ]

    qos_rows = [
        ['<code>RELIABLE</code>', 'Garantit la livraison (retransmission RTPS en cas de perte).', '<code>/forward_position_controller/commands</code>, <code>/joint_states</code>, <code>/master/joint_states</code>, <code>/suturing/*</code>, services.'],
        ['<code>BEST_EFFORT</code>', 'Livraison au mieux sans retransmission (latence minimale).', '<code>/clock</code> (1 kHz) ; recommandé pour <code>/camera/image_raw</code> et le futur pont Dashboard 20 Hz.'],
        ['<code>KEEP_LAST(1)</code>', 'Ne conserve que le dernier échantillon valide (zéro file obsolète).', 'Tous les publishers/subscribers temps réel de <code>master_teleop_node</code> (100 Hz).'],
        ['<code>KEEP_LAST(10..20)</code>', 'Tampon borné évitant les pertes de rafales de messages.', 'Topics FEM (25 Hz), FSM et <code>EpisodeRecorderNode</code> (20 Hz).'],
        ['<code>KEEP_ALL</code>', 'Conserve tous les échantillons jusqu\'à consommation.', 'Non utilisé (risque saturation RAM sur Jetson 7,2 Go sans swap).'],
        ['<code>VOLATILE</code>', 'Un nouvel abonné ne reçoit que les messages futurs.', 'Défaut pour flux dynamiques (commandes, états articulaires, forces FEM).'],
        ['<code>TRANSIENT_LOCAL</code>', 'Mémorisation du dernier message pour abonnés tardifs (latched).', '<code>/tf_static</code>, <code>/robot_description</code>, <code>/suturing/target_points</code>, <code>/suturing/target_markers</code>.'],
        ['<code>Deadline / Lifespan / Liveliness</code>', 'Détection DDS de perte de périodicité, expiration ou crash.', 'Non configurés en DDS ; assurés par watchdogs applicatifs (<code>0,25 s</code> téléop, <code>0,50 s</code> C++).'],
    ]

    perf_rows = [
        ['Acquisition & série ESP32 V2', '50–100 Hz', '<strong>100,3 Hz</strong> mesurés sur matériel réel (<code>scan_us = 3,02 ms</code>, 0 erreur CRC / 43 901 trames)', 'Validé matériel réel'],
        ['Publication commandes ROS 2', '50–100 Hz', '<strong>99,98 Hz</strong> mesurés en exécution (<code>master_teleop_node</code>)', 'Validé matériel + Gazebo'],
        ['Boucle contrôleur Gazebo', '≥ 100 Hz', '<strong>100 Hz</strong> (<code>ForwardCommandController</code> & <code>JointTrajectoryController</code>)', 'Validé en exécution'],
        ['Feedback simulé <code>/joint_states</code>', '50–100 Hz', '<strong>97,5 Hz</strong> (robot seul) / <strong>59,2 Hz</strong> (simu complète GUI + FEM + enregistreur)', 'Validé en exécution'],
        ['Gazebo Real Time Factor (RTF)', '≈ 1,0', '<strong>0,97–0,98</strong> (robot seul) / <strong>0,80</strong> (FEM headless) / <strong>0,62</strong> (GUI + FEM + enregistreur)', 'Mesuré (charge Jetson)'],
        ['Latence logicielle com. (P95)', '< 30 ms', '<strong>7,47–10,33 ms</strong> (robot seul) / <strong>6,40 ms</strong> (simu complète FEM + enregistreur)', 'Validé (3× sous cible)'],
        ['Déphasage dynamique 0,4 Hz', 'Minimisé', 'Réduit de <strong>285,4 ms</strong> à <strong>20,0 ms</strong> (-93%) ; <strong>0,0 ms</strong> sur sinus J6 0,5 Hz', 'Validé HIL + Gazebo'],
        ['Bruit stationnaire angulaire', '< 0,5°', 'Matériel ESP32 : <code>J1=0,40°</code>, <code>J2=0,22°</code>, <code>J5=0,39°</code> ptp ; Gazebo J6 <code>std=0,078°</code>', 'Validé (câblage J4 à vérifier)'],
        ['Erreur de suivi stabilisée', '±1,0°', '<strong>0,001°–0,090°</strong> (poses sans collision) ; répétabilité HOME <strong>0,144°</strong> max', 'Validé HIL + Gazebo'],
        ['Enregistrement Behavior Learning', '20 Hz', '<strong>20,00 Hz</strong> mesurés (<code>mean_dt = 49,998 ms</code>, 274 trames, jitter max 4,36 ms)', 'Validé en exécution'],
        ['Fréquence Dashboard WebSocket', '20 Hz (proposé)', '<em>Non vérifié — pont WebSocket planifié (Chapitre 13)</em>', 'À définir / planifié'],
    ]

    urdf_rows = [
        ['<code>joint_1</code>', 'GPIO34 (ADC1_6)', '<code>base_link → link_1</code>', '(0, 0, 1)', '[-1,571, +1,571]', '2,50 / 1,00', '0,15 / 0,05', '0,0', '+1,0'],
        ['<code>joint_2</code>', 'GPIO35 (ADC1_7)', '<code>link_1 → link_2</code>', '(0, 1, 0)', '[-1,571, +1,571]', '1,20 / 3,40', '0,30 / 0,08', '0,0', '+1,0'],
        ['<code>joint_3</code>', 'GPIO32 (ADC1_4)', '<code>link_2 → link_3</code>', '(0, 1, 0)', '[-1,571, +2,094]', '0,80 / 5,90', '0,30 / 0,08', '-1,571 / 0,0', '-1,0'],
        ['<code>joint_4</code>', 'GPIO33 (ADC1_5)', '<code>link_3 → link_4</code>', '(1, 0, 0)', '[-1,571, +1,571]', '2,50 / 1,00', '0,10 / 0,04', '0,0', '+1,0'],
        ['<code>joint_5</code>', 'GPIO25 (ADC2_8)', '<code>link_4 → link_5</code>', '(0, 1, 0)', '[-1,571, +1,571]', '1,20 / 3,40', '0,20 / 0,05', '0,0', '+1,0'],
        ['<code>joint_6</code>', 'GPIO26 (ADC2_9)', '<code>link_5 → link_6</code>', '(1, 0, 0)', '[-1,571, +1,571]', '2,50 / 1,00', '0,08 / 0,03', '0,0 (centré)', '+1,0'],
    ]

    proto_rows = [
        ['Signaux analogiques', 'Interface électrique', 'Potentiomètres → ESP32 ADC', 'Diviseur 0–3,3 V (12-bit, 11 dB)', '100 Hz (3,02 ms)', 'Filtré Median-5 + One Euro', status_badge('Implémenté et validé en exécution')],
        ['UART / USB Serial', 'Protocole série', 'ESP32-WROOM ↔ Jetson (<code>/dev/ttyUSB0</code>)', 'ASCII <code>T/R</code> + CRC-8 @ 115200 8N1 (~60 B)', '100 Hz / 10 Hz', '0 err / 43 901 trames ; ~5,2 ms', status_badge('Implémenté et validé en exécution')],
        ['ROS 2 / RMW / DDS / RTPS / UDP-SHM', 'Middleware distribué', 'Inter-nœuds sur Jetson Orin Nano', 'CDR sur Fast DDS (<code>rmw_fastrtps_cpp</code>)', '1–1000 Hz', 'QoS RELIABLE/BEST_EFFORT ; P95 6,4–10,3 ms', status_badge('Implémenté et validé en exécution')],
        ['Gazebo Transport', 'Bus simu interne', 'Serveur Gazebo ↔ plugins C++', 'Protobuf sur ZeroMQ interne', '1000 Hz (1 ms)', 'Local synchrone / asynchrone', status_badge('Implémenté et validé en exécution')],
        ['<code>ros_gz_bridge</code>', 'Passerelle logicielle', 'ROS 2 DDS ↔ Gazebo Transport', 'Traduction YAML (<code>ros_gz_bridge.yaml</code>)', '20–1000 Hz', 'Pont C++ officiel ROS-Gazebo', status_badge('Implémenté et validé en exécution')],
        ['Couplage FEM ↔ Gazebo', 'Passerelle applicative', '<code>/silicone_fem_cosim_node</code> → <code>SiliconeTissueSupportSystem</code>', 'JSON sur <code>/cosim/gz/tissue_support_state</code>', '25 Hz → 1 kHz', 'Bidirectionnel (retenue élastoplastique)', status_badge('Implémenté et validé en exécution')],
        ['WebSocket JSON', 'Protocole réseau', 'Jetson Bridge → External Dashboard', 'RFC 6455 texte JSON sur TCP/IP', '20 Hz (proposé)', 'Découplé de la boucle 100 Hz', status_badge('Planifié pour intégration future')],
    ]

    safety_rows = [
        ['Perte communication série', 'Timeout <code>0,25 s</code> → transition automatique vers <code>SIMULATION_ERROR</code> et arrêt des consignes.', 'Watchdog matériel ESP32 Slave (500 ms) + coupure puissance servos.'],
        ['Trames série corrompues', 'Rejet strict CRC-8 (V2) / CRC-16 (C++), vidange RX sans blocage, compteurs diagnostics.', 'Identique + double checksum sur bus ESP32 Slave.'],
        ['Calibration HOME invalide', 'Refus <code>/teleop/arm</code> si <code>cal_valid == false</code> ; vérif immobilité <code>&lt; 50 mV</code> avant NVS.', 'Contrôle supplémentaire butées mécaniques et tension 6 V.'],
        ['Dépassement limites URDF', 'Saturation bornes URDF + drapeau <code>clamped_joints</code> + limitation vitesse.', '<code>JointSafetyGuard</code> C++ + butées physiques + limiteur courant PCA9685.'],
        ['Armement / reprise', 'Démarrage forcé en <code>DISARMED</code>, contrôle écart HOME, rampe minimum-jerk <code>1,5 s</code>.', 'Double confirmation <code>SetArmState(arm=true, operator_confirmed=true)</code>.'],
        ['Collision / erreur mission', 'Collisions DART 100% actives ; <code>/suturing/mission/abort</code> → <code>19_ERROR_RECOVERY</code>.', 'Arrêt d\'urgence matériel indépendant (coupure physique 6 V).'],
    ]

    comp_rows = [
        ['Bras Master', 'Physique 6-DOF (6 potentiomètres + ESP32-WROOM) — <strong>étape transitoire de collecte de démonstrations</strong>', '<strong>Retiré de la boucle d\'exécution</strong> (utilisé uniquement hors-ligne pour enrichir / ré-entraîner le dataset BL)', 'Étape intermédiaire BL'],
        ['Génération de commandes', 'Téléopération humaine temps réel (<code>/master_teleop_node</code> 100 Hz) + contrôleur de référence', '<strong>Inférence Behavior Learning supervisée</strong> (ACT / Diffusion Policy) pilotée par Vision AI + état articulaire', 'Téléop active / BL futur'],
        ['Middleware central', 'NVIDIA Jetson Orin Nano (ROS 2 Jazzy)', 'NVIDIA Jetson Orin Nano (ROS 2 Jazzy + Vision AI + Inférence BL)', 'Opérationnel / BL futur'],
        ['Bras Slave', '<strong>Exclusivement virtuel dans Gazebo Harmonic</strong>', 'Bras physique 6-DOF (ESP32 Slave + PCA9685 + 6× MG996R + gripper 360°)', 'Virtuel actif / Physique futur'],
        ['Feedback Slave', '<code>/joint_states</code> simulé Gazebo (59–100 Hz)', 'Feedback analogique MG996R + synchronisation Digital Twin', 'Simulé actif / Physique futur'],
        ['Peau & Aiguille', 'Modèle silicone FEM 3D (780 tets) + plugin 1 kHz', 'Peau synthétique réelle + Digital Twin synchronisé', 'Simulé validé'],
        ['Vision AI', 'Cibles configurables YAML (<code>suture_targets.yaml</code>)', 'Caméra C920 / MaixSense + segmentation incision temps réel', 'Planifié'],
        ['Dashboard & Digital Twin', 'Contrat JSON WebSocket 20 Hz spécifié (Ch. 13)', 'Dashboard externe connecté en temps réel au Jetson', 'Planifié'],
    ]

    ws_tree = """surgisuture_ws/
├── firmware/
│   ├── master_ros_bridge/master_ros_bridge.ino   # Firmware V2 100 Hz (One Euro + NVS + CRC-8)
│   ├── esp32_master_test/esp32_master_test.ino   # Banc test mono-axe GPIO25 (CRC-16)
│   └── esp32_comm_test/esp32_comm_test.ino       # Banc test Slave GPIO12 (futur matériel)
├── docs/ros2_architecture/                       # Documentation officielle, inventaires & SVG
├── reports/                                      # Rapports et courbes de validation expérimentale
└── src/
    ├── surgisuture_interfaces/                   # 5 .msg, 2 .srv, 1 .action (IDL ROS 2)
    ├── surgisuture_description/                  # URDF/Xacro STEP, STL visuels/collision, GUI
    ├── surgisuture_simulation/                   # Gazebo Harmonic, ros2_control, FEM 3D, plugin C++ 1 kHz
    ├── surgisuture_teleop/                       # master_teleop_node 100 Hz, YAML mapping, benchmark
    ├── surgisuture_learning/                     # EpisodeRecorder 20 Hz LeRobot v2 (.npz / .jsonl)
    ├── surgisuture_mission/                      # Machine à états supervisée 20 états (YAML)
    ├── surgisuture_control/                      # JointSafetyGuard C++ déterministe
    ├── surgisuture_hardware/                     # Transport POSIX série & CRC-16 (banc matériel)
    ├── surgisuture_bringup/                      # Launch système & system_diagnostics_node Jetson
    ├── surgisuture_vision/                       # Squelette package Vision AI (planifié)
    └── surgisuture_moveit/                       # Squelette package MoveIt 2 (planifié)"""

    sample_telem_json = compact_json({
        "mode": "TELEOPERATION",
        "seq": 43901,
        "cal_valid": True,
        "flags_hex": "1B",
        "adc_scan_us": 3013,
        "raw_adc": [2715, 1362, 2507, 0, 0, 1445],
        "voltage_v": [2.33, 1.242, 2.158, 0.142, 0.128, 1.292],
        "raw_master_deg": [-5.95, 53.11, -79.85, 0.0, -40.57, -113.22],
        "filtered_master_deg": [-6.37, 52.9, -79.67, 0.0, -40.57, -113.03],
        "target_slave_rad": [-0.1112, 0.9233, -0.1803, 0.0, -0.7081, -1.5708],
        "actual_slave_rad": [-0.1126, 0.9238, -0.1791, 0.0, -0.7042, -1.5708],
        "tracking_error_deg": [0.08, -0.03, -0.07, 0.0, -0.22, 0.0],
        "clamped_joints": [False, False, False, False, False, True],
        "clocks": {
            "wall_time_ns": 1796999450123456000,
            "ros_time_ns": 1796999450123456000,
            "gazebo_sim_time_ns": 438912000000,
            "esp32_local_us": 439012340,
        },
        "sw_comm_latency_ms": 7.471,
        "gazebo_rtf": 0.9684,
        "data_valid": True,
    })

    dash_example_json = compact_json(dash['example_message'])

    toc_html = '\n'.join(
        f'<li class="toc-item"><a href="#{cid}">'
        f'<span class="toc-title">{esc(title)}</span>'
        f'<span class="toc-dots"></span>'
        f'<span class="toc-pg">{toc_pages.get(cid, "—")}</span>'
        f'</a></li>'
        for cid, title in TOC_ITEMS
    )

    cover_logo_svg = '''
    <svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 120 120" width="76" height="76">
      <rect x="6" y="6" width="108" height="108" rx="22" fill="#0B7E8B" stroke="#53C6D1" stroke-width="3"/>
      <path d="M 30 82 C 30 42, 68 32, 92 42" fill="none" stroke="#FFFFFF" stroke-width="5" stroke-linecap="round"/>
      <path d="M 28 78 L 42 74 M 50 56 L 62 66 M 72 41 L 80 54" stroke="#53C6D1" stroke-width="3.2" stroke-linecap="round"/>
      <circle cx="92" cy="42" r="5.5" fill="#53C6D1"/>
      <circle cx="30" cy="82" r="5.5" fill="#FFFFFF"/>
      <text x="60" y="102" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="13" font-weight="bold" fill="#FFFFFF" letter-spacing="1.5">AI · ROS 2</text>
    </svg>
    '''

    return f'''<!DOCTYPE html>
<html lang="fr">
<head>
<meta charset="utf-8"/>
<title>SURGISUTURE AI — ROS 2 Software Architecture &amp; Communication Interfaces (v1.0)</title>
<style>
  @page {{
    size: A4 portrait;
    margin: 17mm 13mm 16mm 13mm;
    @top-left {{
      content: "SURGISUTURE AI — Architecture Logicielle ROS 2 (v1.0)";
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.4pt;
      color: #647D91;
      border-bottom: 0.6pt solid #D3DFE8;
      padding-bottom: 2.5pt;
    }}
    @top-right {{
      content: string(chapter-title);
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.4pt;
      font-weight: bold;
      color: #0B7E8B;
      border-bottom: 0.6pt solid #D3DFE8;
      padding-bottom: 2.5pt;
    }}
    @bottom-left {{
      content: "Réalisé par Mustapha Laaraj — Responsable ROS 2 & Intégration Robotique";
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.2pt;
      color: #647D91;
      border-top: 0.6pt solid #D3DFE8;
      padding-top: 2.5pt;
    }}
    @bottom-right {{
      content: "Page " counter(page) " / " counter(pages);
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.4pt;
      font-weight: bold;
      color: #12304A;
      border-top: 0.6pt solid #D3DFE8;
      padding-top: 2.5pt;
    }}
  }}

  @page cover {{
    margin: 0;
    @top-left {{ content: none; }}
    @top-right {{ content: none; }}
    @bottom-left {{ content: none; }}
    @bottom-right {{ content: none; }}
  }}

  @page landscape_page {{
    size: A4 landscape;
    margin: 14mm 12mm 14mm 12mm;
    @top-left {{
      content: "SURGISUTURE AI — Architecture Logicielle ROS 2 (v1.0 · Vue Paysage)";
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.4pt;
      color: #647D91;
      border-bottom: 0.6pt solid #D3DFE8;
      padding-bottom: 2.5pt;
    }}
    @top-right {{
      content: string(chapter-title);
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.4pt;
      font-weight: bold;
      color: #0B7E8B;
      border-bottom: 0.6pt solid #D3DFE8;
      padding-bottom: 2.5pt;
    }}
    @bottom-left {{
      content: "Réalisé par Mustapha Laaraj — Responsable ROS 2 & Intégration Robotique";
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.2pt;
      color: #647D91;
      border-top: 0.6pt solid #D3DFE8;
      padding-top: 2.5pt;
    }}
    @bottom-right {{
      content: "Page " counter(page) " / " counter(pages);
      font-family: "Liberation Sans", "DejaVu Sans", sans-serif;
      font-size: 7.4pt;
      font-weight: bold;
      color: #12304A;
      border-top: 0.6pt solid #D3DFE8;
      padding-top: 2.5pt;
    }}
  }}

  * {{ box-sizing: border-box; }}
  body {{
    font-family: "DejaVu Sans", "Liberation Sans", sans-serif;
    font-size: 8.6pt;
    line-height: 1.40;
    color: #1C2B36;
    margin: 0;
    padding: 0;
  }}

  /* Cover */
  .cover {{
    page: cover;
    width: 210mm;
    height: 297mm;
    background: linear-gradient(155deg, #12304A 0%, #12304A 58%, #0B7E8B 100%);
    color: #FFFFFF;
    padding: 22mm 18mm 18mm 18mm;
    display: flex;
    flex-direction: column;
    justify-content: space-between;
  }}
  .cover code {{
    background: rgba(255,255,255,0.16);
    color: #53C6D1;
    font-size: 8.4pt;
  }}
  .cover-top {{
    display: flex;
    justify-content: space-between;
    align-items: center;
    border-bottom: 1.5pt solid rgba(83,198,209,0.5);
    padding-bottom: 7mm;
  }}
  .cover-tag {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 9.5pt;
    letter-spacing: 2pt;
    text-transform: uppercase;
    color: #53C6D1;
    font-weight: bold;
  }}
  .cover-main {{ margin-top: 14mm; margin-bottom: auto; }}
  .cover-title {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 34pt;
    font-weight: bold;
    letter-spacing: 1pt;
    margin: 0 0 4mm 0;
    color: #FFFFFF;
  }}
  .cover-subtitle {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 16pt;
    color: #53C6D1;
    margin: 0 0 9mm 0;
    line-height: 1.3;
  }}
  .cover-bar {{
    width: 58mm;
    height: 2.2mm;
    background: #53C6D1;
    border-radius: 2mm;
    margin-bottom: 9mm;
  }}
  .cover-summary {{
    font-size: 9.8pt;
    line-height: 1.52;
    color: #E3EFF5;
    max-width: 168mm;
  }}
  .cover-meta {{
    background: rgba(255,255,255,0.09);
    border: 1pt solid rgba(83,198,209,0.45);
    border-radius: 3mm;
    padding: 5.5mm 7.5mm;
    margin-top: 11mm;
  }}
  .cover-meta table {{ width: 100%; border-collapse: collapse; font-size: 9pt; }}
  .cover-meta td {{
    padding: 2mm 2.5mm;
    border-bottom: 0.4pt solid rgba(255,255,255,0.14);
    vertical-align: top;
  }}
  .cover-meta tr:last-child td {{ border-bottom: none; }}
  .cover-meta .k {{ color: #53C6D1; font-weight: bold; width: 32%; }}
  .cover-meta .v {{ color: #FFFFFF; }}
  .cover-footer {{
    font-size: 7.5pt;
    color: #BFD3DF;
    border-top: 0.6pt solid rgba(255,255,255,0.25);
    padding-top: 3.5mm;
    display: flex;
    justify-content: space-between;
  }}

  /* Headings */
  h1 {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 14.2pt;
    font-weight: bold;
    color: #12304A;
    border-bottom: 1.8pt solid #0B7E8B;
    padding-bottom: 1.8mm;
    margin: 0 0 3.5mm 0;
    string-set: chapter-title content();
    page-break-after: avoid;
  }}
  h2 {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 10.6pt;
    font-weight: bold;
    color: #0B7E8B;
    margin: 4mm 0 1.8mm 0;
    page-break-after: avoid;
  }}
  h3 {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 9.2pt;
    font-weight: bold;
    color: #12304A;
    margin: 3mm 0 1.4mm 0;
    page-break-after: avoid;
  }}
  h4 {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 8.6pt;
    font-weight: bold;
    color: #12304A;
    margin: 1.8mm 0 0.8mm 0;
    page-break-after: avoid;
  }}
  p {{ margin: 0 0 2.2mm 0; text-align: justify; }}
  ul, ol {{ margin: 0 0 2.5mm 0; padding-left: 5mm; }}
  li {{ margin-bottom: 0.8mm; }}

  .chapter {{ page-break-before: always; }}
  .flow-chapter {{ margin-top: 6mm; }}
  .landscape-section {{ page: landscape_page; page-break-before: always; }}

  /* Table of Contents */
  .toc-list {{ list-style: none; padding: 0; margin: 4mm 0 0 0; }}
  .toc-item {{
    padding: 1.8mm 0;
    font-size: 9.2pt;
  }}
  .toc-item a {{
    text-decoration: none;
    color: #12304A;
    display: flex;
    align-items: baseline;
  }}
  .toc-title {{ font-weight: bold; white-space: nowrap; }}
  .toc-dots {{
    flex: 1;
    border-bottom: 0.7pt dotted #9BB0BF;
    margin: 0 3mm;
  }}
  .toc-pg {{
    font-weight: bold;
    color: #0B7E8B;
    min-width: 10mm;
    text-align: right;
  }}

  /* Code */
  code {{
    font-family: "DejaVu Sans Mono", "Liberation Mono", monospace;
    font-size: 7.3pt;
    background: #F0F5F8;
    color: #12304A;
    padding: 0.3pt 2pt;
    border-radius: 2pt;
    word-break: break-word;
  }}
  pre.code-block {{
    font-family: "DejaVu Sans Mono", "Liberation Mono", monospace;
    font-size: 6.9pt;
    line-height: 1.28;
    background: #F4F7FA;
    border-left: 2.5pt solid #0B7E8B;
    border-top: 0.5pt solid #D9E4EC;
    border-right: 0.5pt solid #D9E4EC;
    border-bottom: 0.5pt solid #D9E4EC;
    padding: 2mm 2.8mm;
    margin: 1.8mm 0 2.8mm 0;
    white-space: pre-wrap;
    word-break: break-word;
    page-break-inside: avoid;
  }}

  /* Tables */
  .table-wrap {{ margin: 2mm 0 3.2mm 0; }}
  .table-caption {{
    font-size: 8pt;
    color: #12304A;
    margin-bottom: 1.2mm;
    page-break-after: avoid;
  }}
  table.data-table {{
    width: 100%;
    border-collapse: collapse;
    font-size: 7.4pt;
    line-height: 1.26;
    table-layout: fixed;
  }}
  table.small-table {{ font-size: 6.8pt; line-height: 1.22; }}
  table.data-table thead {{ display: table-header-group; }}
  table.data-table tr {{ page-break-inside: avoid; }}
  table.data-table th {{
    background: #12304A;
    color: #FFFFFF;
    font-family: "Liberation Sans", sans-serif;
    font-weight: bold;
    text-align: left;
    padding: 1.6mm 1.5mm;
    border: 0.5pt solid #12304A;
    word-wrap: break-word;
  }}
  table.data-table td {{
    padding: 1.3mm 1.5mm;
    border: 0.45pt solid #D4E0E8;
    vertical-align: top;
    word-wrap: break-word;
    overflow-wrap: break-word;
  }}
  table.data-table tbody tr:nth-child(even) td {{ background: #F4F7FA; }}
  table.data-table tbody tr:nth-child(odd) td {{ background: #FFFFFF; }}

  /* Status Badges */
  .badge {{
    display: inline-block;
    font-family: "Liberation Sans", sans-serif;
    font-size: 6.3pt;
    font-weight: bold;
    padding: 0.7pt 3pt;
    border-radius: 2pt;
    line-height: 1.2;
  }}
  .badge-ok   {{ background: #DCF2EE; color: #0B5E54; border: 0.5pt solid #0B7E8B; }}
  .badge-teal {{ background: #E3F4F8; color: #12304A; border: 0.5pt solid #53C6D1; }}
  .badge-plan {{ background: #FFF4E5; color: #8A4F08; border: 0.5pt solid #D9822B; }}
  .badge-grey {{ background: #EDF1F5; color: #4A6072; border: 0.5pt solid #647D91; }}

  /* Crisp Full-Width Vector Figures */
  .fig-box {{
    margin: 2.2mm 0 3.2mm 0;
    padding: 2.2mm;
    background: #FFFFFF;
    border: 0.7pt solid #D3DFE8;
    border-radius: 2mm;
    text-align: center;
    page-break-inside: avoid;
  }}
  .vec-fig {{
    width: 100%;
    height: auto;
    object-fit: contain;
    display: block;
    margin: 0 auto;
  }}
  .fig-box figcaption {{
    font-size: 7.7pt;
    color: #4A6072;
    margin-top: 1.6mm;
    text-align: center;
  }}

  /* KPI & Cards */
  .kpi-grid {{
    display: flex;
    gap: 2.8mm;
    margin: 2.5mm 0 3.5mm 0;
    page-break-inside: avoid;
  }}
  .kpi-card {{
    flex: 1;
    background: #F4F7FA;
    border-top: 2.4pt solid #0B7E8B;
    border-right: 0.5pt solid #D4E0E8;
    border-bottom: 0.5pt solid #D4E0E8;
    border-left: 0.5pt solid #D4E0E8;
    border-radius: 2mm;
    padding: 2mm 2.5mm;
    text-align: center;
  }}
  .kpi-val {{
    font-family: "Liberation Sans", sans-serif;
    font-size: 12.2pt;
    font-weight: bold;
    color: #12304A;
  }}
  .kpi-lbl {{ font-size: 7.1pt; color: #647D91; margin-top: 0.6mm; }}

  .info-panel {{
    background: #F4F7FA;
    border-left: 2.8pt solid #0B7E8B;
    padding: 2.2mm 3.2mm;
    margin: 2mm 0 2.8mm 0;
    font-size: 8.1pt;
    page-break-inside: avoid;
  }}
  .iface-card {{
    margin-bottom: 2.6mm;
    padding-bottom: 1.5mm;
    border-bottom: 0.5pt solid #E1EBF2;
    page-break-inside: avoid;
  }}
  .iface-split {{
    display: flex;
    gap: 3mm;
    align-items: flex-start;
  }}
  .iface-code {{ width: 34%; }}
  .iface-tbl  {{ width: 66%; }}
  .iface-tbl .table-wrap {{ margin: 0; }}
  .muted {{ color: #647D91; font-weight: normal; font-size: 7.4pt; }}
  .two-col {{ display: flex; gap: 3.5mm; }}
  .two-col > div {{ flex: 1; }}
</style>
</head>
<body>

<!-- ===================================================================== -->
<!-- COVER PAGE                                                            -->
<!-- ===================================================================== -->
<section class="cover">
  <div class="cover-top">
    <div>
      <div class="cover-tag">Documentation d'Architecture Logicielle Officielle</div>
      <div style="font-size:8.4pt; color:#C4DAE6; margin-top:1.2mm;">Démonstrateur de Recherche en Suture Robotique — Support Silicone Synthétique</div>
    </div>
    <div>{cover_logo_svg}</div>
  </div>

  <div class="cover-main">
    <div class="cover-title">SURGISUTURE AI</div>
    <div class="cover-subtitle">ROS 2 Software Architecture &amp; Communication Interfaces</div>
    <div class="cover-bar"></div>
    <p class="cover-summary">
      Référence technique complète de l'architecture logicielle ROS 2 Jazzy du projet SURGISUTURE AI,
      établie par audit direct du code source, des interfaces IDL, des contrôleurs Gazebo Harmonic,
      du solveur FEM tétraédrique 3D et de la chaîne de téléopération temps réel
      <em>Master Physique (ESP32-WROOM) → Middleware NVIDIA Jetson Orin Nano → Slave Virtuel Gazebo</em>.
    </p>

    <div class="cover-meta">
      <table>
        <tr><td class="k">Version du document</td><td class="v">v1.0 — Référence d'audit vérifiée sur workspace actif</td></tr>
        <tr><td class="k">Auteur</td><td class="v"><strong>Réalisé par Mustapha Laaraj</strong></td></tr>
        <tr><td class="k">Rôle</td><td class="v">Responsable ROS 2 &amp; Intégration Robotique</td></tr>
        <tr><td class="k">Date de génération</td><td class="v">{today_str}</td></tr>
        <tr><td class="k">Plateforme auditée</td><td class="v">NVIDIA Jetson Orin Nano · Ubuntu 24.04.5 LTS · ROS 2 Jazzy · Gazebo Harmonic 8.15</td></tr>
        <tr><td class="k">Périmètre actuel</td><td class="v">Collecte Hardware-to-Simulation (Bras Master = étape intermédiaire pour le Behavior Learning)</td></tr>
        <tr><td class="k">Workspace source</td><td class="v"><code>/home/team/surgisuture_ws</code> (11 packages, 22 nœuds, 36 topics, 20 services, 3 actions)</td></tr>
      </table>
    </div>
  </div>

  <div class="cover-footer">
    <span>SURGISUTURE AI · Architecture ROS 2 v1.0</span>
    <span>Typographie : Liberation Sans / DejaVu Sans / DejaVu Sans Mono (substitution Linux documentée)</span>
  </div>
</section>

<!-- ===================================================================== -->
<!-- TABLE OF CONTENTS                                                     -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1>Table des Matières</h1>
  <p>
    Ce document constitue le référentiel officiel d'architecture logicielle ROS 2 pour l'équipe d'ingénierie SURGISUTURE AI.
    Chaque composant est classé selon son statut réel constaté lors de l'audit :
    {status_badge('Implémenté et validé en exécution')},
    {status_badge('Implémenté et validé par tests unitaires')},
    {status_badge('Implémenté (banc test matériel)')} ou
    {status_badge('Planifié pour intégration future')}.
  </p>
  <ul class="toc-list">
    {toc_html}
  </ul>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 1 — EXECUTIVE SUMMARY                                         -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch1">Chapitre 1 — Résumé Exécutif</h1>
  <p>
    <strong>SURGISUTURE AI</strong> est un démonstrateur de recherche en suture robotique supervisée, dédié exclusivement aux modèles
    de peau synthétique en silicone sous supervision humaine. Le projet combine une interface de téléopération intuitive à
    6 degrés de liberté (6-DOF), une simulation physique réaliste couplant dynamique rigide (Gazebo Harmonic / DART 1 kHz) et
    mécanique des milieux continus déformables (FEM tétraédrique 3D), ainsi qu'un pipeline de collecte de démonstrations destiné au
    <em>Behavior Learning</em> (Behavior Cloning, ACT, Diffusion Policy).
  </p>

  <div class="kpi-grid">
    <div class="kpi-card"><div class="kpi-val">11</div><div class="kpi-lbl">Packages ROS 2 Jazzy</div></div>
    <div class="kpi-card"><div class="kpi-val">100 Hz</div><div class="kpi-lbl">Boucle Téléop ESP32 → Gazebo</div></div>
    <div class="kpi-card"><div class="kpi-val">7,5–10,3 ms</div><div class="kpi-lbl">Latence Logicielle P95</div></div>
    <div class="kpi-card"><div class="kpi-val">15 + 12</div><div class="kpi-lbl">Étapes &amp; Sous-États Suture</div></div>
  </div>

  <h2>1.1 Rôle Transitoire du Bras Master &amp; Périmètre Actuel</h2>
  <p>
    Dans la stratégie de développement de SURGISUTURE AI, <strong>le bras Master physique constitue uniquement une étape intermédiaire
    dédiée au Behavior Learning</strong> : il sert d'interface ergonomique de démonstration humaine afin de générer des trajectoires
    synchronisées propres (<code>EpisodeRecorderNode</code> → dataset LeRobot v2) pour l'entraînement futur des politiques d'apprentissage
    par imitation (Behavior Cloning, ACT, Diffusion Policy). À la date de cet audit, cette étape s'exécute en mode
    <strong>Hardware-to-Simulation</strong> (Master physique ESP32 → Slave <strong>exclusivement virtuel dans Gazebo Harmonic</strong>).
    Dans l'architecture cible finale, une fois le modèle de Behavior Learning entraîné et validé, <strong>le bras Master est retiré de la
    boucle d'exécution</strong> : le robot Slave (virtuel puis physique via ESP32 Slave / PCA9685 / MG996R) est piloté en autonomie
    supervisée par la politique apprise couplée à la Vision AI.
  </p>

  <h2>1.2 Composants Logiciels Principaux</h2>
  <ul>
    <li><strong>Acquisition embarquée &amp; Téléopération 100 Hz</strong> (<code>firmware/master_ros_bridge</code> &amp; <code>surgisuture_teleop</code>) : acquisition ADC 12-bit avec filtre Médian-5 et One Euro adaptatif, trame compacte CRC-8 sur USB Serial (115200 baud), pont ROS 2 non bloquant avec 5 modes sûrs (<code>DISARMED</code>, <code>CALIBRATION</code>, <code>TELEOPERATION</code>, <code>PAUSED</code>, <code>SIMULATION_ERROR</code>) et commande directe <code>ForwardCommandController</code>.</li>
    <li><strong>Simulation Physique &amp; Co-Simulation FEM 3D</strong> (<code>surgisuture_description</code> &amp; <code>surgisuture_simulation</code>) : pile <code>gz_ros2_control</code> à 100 Hz, solveur FEM 3D tétraédrique à 25 Hz (780 tétraèdres P1 sur peau silicone incisée), plugin C++ Gazebo <code>SiliconeTissueSupportSystem</code> à 1 kHz assurant le maintien physique de l'aiguille relâchée dans le tissu, et contrôleur déterministe 15 étapes / 12 sous-états de relâchement et re-saisie dynamique.</li>
    <li><strong>Enregistrement Behavior Learning</strong> (<code>surgisuture_learning</code>) : nœud <code>surgisuture_episode_recorder</code> synchronisé à 20 Hz exportant des épisodes segmentés au format LeRobot v2 (<code>.npz</code> + <code>.jsonl</code> + <code>metadata.json</code>), séparant rigoureusement observations, actions commandées et validité des données.</li>
    <li><strong>Modules préparés pour la suite</strong> : supervision Jetson (<code>surgisuture_bringup</code>), garde de sécurité C++ (<code>surgisuture_control</code>), transport série CRC-16 pour futur matériel (<code>surgisuture_hardware</code>), FSM 20 états (<code>surgisuture_mission</code>), squelettes Vision AI (<code>surgisuture_vision</code>) et MoveIt 2 (<code>surgisuture_moveit</code>), ainsi que le contrat WebSocket pour le Dashboard externe (Chapitre 13).</li>
  </ul>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 2 — GLOBAL SYSTEM ARCHITECTURE                                -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch2">Chapitre 2 — Architecture Globale du Système</h1>
  <p>
    L'architecture globale de SURGISUTURE AI s'organise en quatre couches découplées : (1) le <strong>matériel physique</strong>
    (bras Master passif et microcontrôleur ESP32-WROOM), (2) le <strong>middleware central ROS 2 Jazzy</strong> hébergé sur
    NVIDIA Jetson Orin Nano, (3) le <strong>simulateur physique Gazebo Harmonic</strong> exécutant le bras Slave virtuel et le couplage
    tissulaire à 1 kHz, et (4) les <strong>applications externes</strong> (Dashboard Web et Digital Twin développés séparément).
  </p>
  {fig_block('01_global_system_architecture.svg', 1, 'Architecture globale du système SURGISUTURE AI (traits pleins : flux implémentés ; traits pointillés : intégrations planifiées).', 135)}

  <h2>2.1 Séparation des Domaines d'Exécution</h2>
  <ul>
    <li><strong>Boucle critique temps réel (100 Hz)</strong> : <code>ESP32-WROOM → /master_teleop_node → /forward_position_controller → Gazebo Slave → /joint_states</code>. Exécutée sur horloge murale (<code>use_sim_time: False</code>) avec QoS bornée <code>KEEP_LAST(1)</code> afin qu'aucun module annexe (FEM, enregistrement, Dashboard ou Vision AI) ne bloque le contrôle articulaire.</li>
    <li><strong>Boucle physique &amp; mission supervisée (20–25 Hz / 1 kHz)</strong> : le solveur FEM 3D calcule déformations, forces 6 axes et détection d'émergence à 25 Hz et alimente le plugin C++ Gazebo à 1 kHz via <code>ros_gz_bridge</code>.</li>
    <li><strong>Boucle d'observation &amp; supervision (1–20 Hz)</strong> : <code>/surgisuture_episode_recorder</code> (20 Hz), <code>/system_diagnostics_node</code> (1 Hz) et la future passerelle WebSocket Dashboard (20 Hz proposé) consomment les topics en lecture seule.</li>
  </ul>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 3 — ROS 2 WORKSPACE ARCHITECTURE                              -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch3">Chapitre 3 — Architecture du Workspace ROS 2</h1>
  <p>
    Le workspace <code>/home/team/surgisuture_ws</code> regroupe <strong>11 packages ROS 2</strong> (construits via <code>colcon build --symlink-install</code>)
    complétés par le répertoire <code>firmware/</code> (3 firmwares Arduino/ESP32) et les répertoires <code>docs/</code> et <code>reports/</code>.
  </p>

  {make_table(['Package', 'Langage', 'Responsabilité principale', 'Dépendances clés', 'Statut'], pkg_rows, 1, 'Inventaire exhaustif des 11 packages du workspace surgisuture_ws.', ['19%', '11%', '31%', '23%', '16%'], small=True)}

  <h2>3.1 Arborescence Réelle du Workspace</h2>
  <pre class="code-block">{esc(ws_tree)}</pre>

  <h2>3.2 Graphe de Dépendances entre Packages</h2>
  <p>
    <code>surgisuture_interfaces</code> et <code>surgisuture_description</code> forment le socle partagé (contrats IDL et modèle URDF/STEP).
    Les couches applicatives s'appuient sur ce socle sans dépendance circulaire.
  </p>
  {fig_block('02_ros2_package_architecture.svg', 2, 'Architecture et graphe de dépendances des 11 packages ROS 2 du workspace SURGISUTURE AI.', 102)}
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 4 — ROS 2 NODES ARCHITECTURE (LANDSCAPE FOR WIDE TABLE & GRAPH)-->
<!-- ===================================================================== -->
<section class="landscape-section">
  <h1 id="ch4">Chapitre 4 — Architecture des Nœuds ROS 2</h1>
  <p>
    L'audit statique du code source et l'introspection runtime recensent <strong>22 ensembles de nœuds</strong> couvrant l'acquisition
    série, la téléopération 6-DOF, la simulation Gazebo/<code>ros2_control</code>, la co-simulation FEM, la mission chirurgicale,
    l'enregistrement Behavior Learning, les diagnostics et deux nœuds planifiés (<code>/surgisuture_vision_node</code> et <code>/dashboard_ws_bridge</code>).
    Cette section utilise une mise en page paysage A4 afin de garantir la lisibilité intégrale de la matrice des nœuds et du graphe de calcul complet.
  </p>

  {make_table(['Nœud', 'Package', 'Fonction', 'Subscribers', 'Publishers', 'Services', 'Actions', 'Statut'], node_rows, 2, 'Inventaire complet des nœuds ROS 2 audités dans surgisuture_ws (format paysage).', ['12%', '10%', '19%', '15%', '16%', '11%', '7%', '10%'], small=True)}
</section>

<section class="landscape-section">
  <h2>4.1 Graphe Complet de Calcul ROS 2 (Vue Globale)</h2>
  <p>
    La Figure 3 synthétise le graphe de calcul complet audité (équivalent structuré de <code>rqt_graph</code>) reliant le Master physique
    ESP32, les contrôleurs <code>ros2_control</code>, Gazebo Harmonic, la co-simulation FEM 3D, le contrôleur de mission et l'enregistreur d'épisodes.
  </p>
  {fig_block('03_ros2_computation_graph.svg', 3, 'Graphe complet de calcul ROS 2 audité du démonstrateur SURGISUTURE AI (ellipses : nœuds ; rectangles : topics).', 142)}
</section>

<section class="chapter">
  <h2>4.2 Fiches Techniques des Nœuds Critiques &amp; Sous-Systèmes</h2>
  <ul>
    <li><strong><code>/master_teleop_node</code></strong> (<code>surgisuture_teleop</code>, 100 Hz) : thread lecteur série non bloquant vidant le tampon RX OS pour ne conserver que la dernière trame CRC-8 valide ; mapping exact 6-DOF, limites URDF, deadband hystérétique <code>0,004 rad</code>, rampe quintique <code>1,5 s</code> ; bascule en <code>SIMULATION_ERROR</code> sur perte série &gt; 250 ms ou gel <code>/joint_states</code> &gt; 1 s.</li>
    <li><strong><code>/suturing_mission_controller</code></strong> (<code>surgisuture_simulation</code>, 20 Hz) : supervise les 15 étapes de suture et les 12 sous-états dynamiques de relâchement/re-saisie (Étapes 09 et 13) via <code>kinematics.py</code>, les services atomiques de <code>/needle_attachment_manager</code> et les retours d'émergence de <code>/silicone_fem_cosim_node</code>.</li>
    <li><strong><code>/silicone_fem_cosim_node</code></strong> (<code>surgisuture_simulation</code>, 25 Hz) : solveur linéaire tétraédrique 3D (780 tétraèdres P1, 3 régimes physiques), publie le torseur 6 axes et l'émergence, et pilote à 25 Hz le plugin C++ 1 kHz <code>SiliconeTissueSupportSystem</code> dans Gazebo.</li>
    <li><strong><code>/needle_attachment_manager</code></strong> (<code>surgisuture_simulation</code>, 20 Hz) : garantit l'atomicité des transferts <code>DetachableJoint</code> entre Zone B, Gripper <code>link_6</code>, Zone D et tissu libre en vérifiant les états avant tout détachement.</li>
    <li><strong><code>/surgisuture_episode_recorder</code></strong> (<code>surgisuture_learning</code>, 20 Hz) : agrège 15 topics sans bloquer la boucle 100 Hz, résout <code>base_link → tool0</code> via TF2, et maintient <code>gripper_measured_position = None</code> en l'absence de capteur physique.</li>
    <li><strong><code>/system_diagnostics_node</code></strong> (<code>surgisuture_bringup</code>, 1 Hz) : surveille RAM, disque, CPU et zones thermiques du Jetson, publie <code>/diagnostics</code> et un heartbeat <code>SafetyState</code> en <code>MODE_DISARMED</code>.</li>
  </ul>
  {fig_block('04_nodes_topics_communication.svg', 4, 'Architecture de communication Nœuds–Topics par domaines fonctionnels (Téléop, Simulation, FEM/Mission, Learning).', 94)}
  {fig_block('15_master_acquisition_subsystems.svg', 5, 'Sous-système d\'acquisition Master ESP32 V2 (GPIO préservés, Median-5, NVS, One Euro, CRC-8).', 55)}
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 5 — ROS 2 TOPICS ARCHITECTURE (LANDSCAPE FOR 9-COLUMN TABLE)  -->
<!-- ===================================================================== -->
<section class="landscape-section">
  <h1 id="ch5">Chapitre 5 — Architecture des Topics ROS 2</h1>
  <p>
    L'architecture repose sur <strong>36 groupes de topics</strong> partitionnés par nature physique. Règle stricte appliquée partout :
    <strong>ne jamais confondre consignes commandées</strong> (<code>/forward_position_controller/commands</code>, <code>target_slave_rad</code>),
    <strong>états simulés réels</strong> (<code>/joint_states</code>, <code>actual_slave_rad</code>) et <strong>mesures brutes Master</strong>
    (<code>raw_adc</code>, <code>voltage_v</code>, <code>/master/joint_states</code>).
  </p>

  {make_table(['Topic', 'Type de message', 'Publisher', 'Subscriber', 'Fréq.', 'QoS', 'Unité', 'Description', 'Statut'], topic_rows, 3, 'Inventaire complet des topics ROS 2 audités dans SURGISUTURE AI (format paysage).', ['15%', '12%', '11%', '13%', '7%', '11%', '7%', '15%', '9%'], small=True)}
</section>

<section class="chapter">
  <h2>5.1 Classification Sémantique &amp; Exemple Runtime Authentique</h2>
  <div class="two-col">
    <div>
      <ul>
        <li><strong>ADC &amp; tensions brutes</strong> : <code>raw_adc</code>, <code>voltage_v</code> dans <code>/master_teleop/sync_telemetry</code> (trame <code>R</code> 10 Hz) et <code>hardware/esp32_master/raw_adc</code>.</li>
        <li><strong>Master calibré</strong> : <code>/master/joint_states</code> (100 Hz) et <code>filtered_master_deg</code> (référencé HOME NVS).</li>
        <li><strong>Consignes cibles Slave</strong> : <code>/forward_position_controller/commands</code> (100 Hz) et <code>/joint_trajectory_controller/joint_trajectory</code>.</li>
        <li><strong>États réels Gazebo &amp; vitesses</strong> : <code>/joint_states</code> publié par <code>/joint_state_broadcaster</code> (59–100 Hz).</li>
      </ul>
    </div>
    <div>
      <ul>
        <li><strong>Pose TCP &amp; Aiguille</strong> : <code>base_link → tool0</code> via <code>/tf</code> et <code>/suturing/needle_pose</code> (20 Hz).</li>
        <li><strong>Cibles Suture</strong> : <code>/suturing/target_points</code> (<code>SuturingPointPair</code>, latched <code>TRANSIENT_LOCAL</code>).</li>
        <li><strong>Forces FEM &amp; Déformation</strong> : <code>/cosim/reaction_wrench</code> (N, N·m), <code>/cosim/interaction_state</code>, <code>/cosim/deformed_silicone_mesh</code>.</li>
        <li><strong>Mission &amp; Sécurité</strong> : <code>/suturing/mission_status</code>, <code>/suturing/fsm/state</code>, <code>/safety/heartbeat</code>, <code>/diagnostics</code>.</li>
      </ul>
    </div>
  </div>

  <h3>Extrait Réel Runtime de <code>/master_teleop/sync_telemetry</code> (ESP32 V2 100 Hz + Gazebo Harmonic)</h3>
  <pre class="code-block">{esc(sample_telem_json)}</pre>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 6 — ROS 2 SERVICES ARCHITECTURE (LANDSCAPE TABLE + PORTRAIT)  -->
<!-- ===================================================================== -->
<section class="landscape-section">
  <h1 id="ch6">Chapitre 6 — Architecture des Services ROS 2</h1>
  <p>
    Les services ROS 2 encadrent les transactions synchrones d'état : calibration HOME sur NVS, transitions sûres de téléopération,
    transferts atomiques de l'aiguille, réinitialisation FEM, contrôle d'enregistrement et supervision FSM (<strong>20 services</strong> audités).
  </p>

  {make_table(['Service', 'Type', 'Serveur', 'Client', 'Requête', 'Réponse', 'Fonction', 'Statut'], srv_rows, 4, 'Inventaire complet des services ROS 2 audités (format paysage).', ['15%', '12%', '13%', '11%', '11%', '11%', '17%', '10%'], small=True)}
</section>

<section class="chapter">
  <h2>6.1 Préconditions, Comportement d'Exécution &amp; Séquence</h2>
  <ul>
    <li><strong><code>/calibrate_master_zero</code></strong> : passe en <code>CALIBRATION</code>, envoie <code>C\n</code> à l'ESP32 (50 trames sur 0,5 s). Succès si écart pic-à-pic &lt; 50 mV sur les 6 axes (<code>ACK,CAL_OK</code> écrit en NVS) ; rejet sûr si mouvement détecté (<code>ERR,CAL_MOVED</code>, ancienne calibration conservée) ou timeout &gt; 2,5 s.</li>
    <li><strong><code>/teleop/arm</code></strong> : vérifie 4 préconditions (série &lt; 250 ms, <code>cal_valid == true</code>, <code>/joint_states</code> &lt; 1 s, offset Master dans la borne HOME) avant d'armer la rampe quintique 1,5 s et basculer en <code>TELEOPERATION</code>.</li>
    <li><strong>Transferts atomiques d'aiguille</strong> (<code>/suturing/needle/attach</code>, <code>release</code>, <code>handoff_to_holder</code>, <code>handoff_to_reposition</code>) : vérifient l'attachement cible avant tout détachement source (anti-chute).</li>
    <li><strong><code>/learning/start_episode</code> &amp; <code>stop_episode</code></strong> : segmentent et exportent proprement <code>trajectory.jsonl</code>, <code>episode_arrays.npz</code> et <code>metadata.json</code>.</li>
  </ul>
  {fig_block('05_service_sequence.svg', 6, 'Séquence des services ROS 2 : calibration HOME NVS, armement sécurisé et transfert atomique d\'aiguille.', 102)}

  <!-- CHAPTER 7 FLOWS CLEANLY RIGHT BELOW IF SPACE ALLOWS OR ON NEXT PAGE -->
  <div class="chapter">
    <h1 id="ch7">Chapitre 7 — Architecture des Actions ROS 2</h1>
    <p>
      Les actions ROS 2 gèrent les exécutions longues avec <em>Feedback</em> continu et annulation (<em>Cancel</em>). L'audit distingue
      les actions standards <code>ros2_control</code> (actives) de l'action métier <code>ExecuteSuturingStep</code> (compilée dans
      <code>surgisuture_interfaces</code>, serveur/client planifiés).
    </p>

    {make_table(['Action', 'Type', 'Serveur', 'Client', 'Goal', 'Feedback', 'Result', 'Statut'], act_rows, 5, 'Inventaire complet des actions ROS 2.', ['16%', '14%', '13%', '11%', '14%', '12%', '10%', '10%'], small=True)}

    <h2>7.1 Mécanisme Goal – Feedback – Result, Annulation et Timeouts</h2>
    <ul>
      <li><strong><code>FollowJointTrajectory</code> (Implémenté et actif)</strong> : exposé par <code>/joint_trajectory_controller</code> et <code>/gripper_controller</code> (tolérances d'arrêt <code>0,02 rad/s</code> et <code>0,002 m/s</code>, supervision 20 Hz, annulation préemptive). Note : <code>/suturing_mission_controller</code> publie actuellement en mode topic direct avec supervision fermée 20 Hz.</li>
      <li><strong><code>ExecuteSuturingStep</code> (Interface prête, serveur/client planifiés)</strong> : prévu pour piloter une étape unitaire supervisée avec publication continue de <code>current_phase</code> et <code>progress_ratio</code>, timeout par étape et reprise vers <code>19_ERROR_RECOVERY</code>.</li>
    </ul>
    {fig_block('06_action_sequence.svg', 7, 'Séquence d\'action ROS 2 : Goal Request → Feedback continu → Cancel optionnel → Result.', 100)}
  </div>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 8 — CUSTOM ROS 2 INTERFACES                                   -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch8">Chapitre 8 — Interfaces ROS 2 Personnalisées (<code>surgisuture_interfaces</code>)</h1>
  <p>
    Toutes les interfaces personnalisées sont centralisées dans <code>surgisuture_interfaces</code> (génération IDL via
    <code>rosidl_default_generators</code>). Chaque définition ci-dessous est extraite directement des fichiers sources du workspace.
  </p>
  {''.join(iface_blocks)}
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 9 — COMMUNICATION PROTOCOLS                                   -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch9">Chapitre 9 — Protocoles de Communication</h1>
  <p>
    SURGISUTURE AI sépare rigoureusement les <strong>interfaces électriques</strong> (signaux analogiques 0–3,3 V et liaison UART/USB),
    les <strong>protocoles réseau/middleware</strong> (ROS 2 RMW, Fast DDS, OMG RTPS, UDP/IP, WebSocket) et les <strong>passerelles
    logicielles</strong> (<code>ros_gz_bridge</code>, couplage FEM 1 kHz, futur pont WebSocket).
  </p>
  {fig_block('08_dds_rtps_udp_protocol_stack.svg', 8, 'Pile protocolaire complète : signaux électriques, UART CRC-8, pile ROS 2 / Fast DDS / RTPS / UDP-IP et passerelles.', 96)}
  {make_table(['Couche / Mécanisme', 'Catégorie', 'Source ↔ Destination', 'Format de données', 'Fréquence', 'Fiabilité & Latence', 'Statut'], proto_rows, 14, 'Synthèse des couches et protocoles de communication.', ['15%', '12%', '16%', '17%', '10%', '19%', '11%'], small=True)}

  <h2>9.1 Relation entre ROS 2, RMW, DDS, RTPS, UDP et IP</h2>
  <p>
    Sous ROS 2 Jazzy, <code>rclpy</code> et <code>rclcpp</code> s'appuient sur la couche <strong>RMW</strong> implémentée par
    <strong>eProsima Fast DDS</strong> (<code>rmw_fastrtps_cpp</code>). Fast DDS sérialise chaque message en binaire <strong>CDR</strong> et
    l'encapsule dans le protocole filaire <strong>OMG RTPS</strong> (découverte dynamique, heartbeats, retransmissions sélectives en
    <code>RELIABLE</code>). En local sur le Jetson Orin Nano, Fast DDS exploite <strong>UDP/IPv4 loopback</strong> et <strong>mémoire
    partagée (SHM)</strong>, maintenant une latence logicielle P95 de <strong>6,4 à 10,3 ms</strong>.
  </p>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 10 — MASTER-SLAVE TELEOPERATION                               -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch10">Chapitre 10 — Téléopération Master–Slave (Étape de Collecte Behavior Learning)</h1>
  <p>
    La chaîne de téléopération relie le bras passif physique Master (6 potentiomètres 270° / 3,3 V) au bras Slave virtuel Gazebo Harmonic à
    <strong>100 Hz</strong>. <strong>Son rôle est strictement celui d'une étape intermédiaire de collecte de démonstrations expertes pour le
    Behavior Learning</strong> : garantir un suivi fluide, sans déphasage ni oscillation afin que les paires <em>(observation, action)</em>
    enregistrées soient directement exploitables pour entraîner les politiques autonomes supervisées.
  </p>
  {fig_block('07_teleop_sequence.svg', 9, 'Séquence temps réel complète de téléopération Master Physique (ESP32) → Jetson ROS 2 → Gazebo Slave Virtuel.', 70)}

  <h2>10.1 Acquisition, Calibration HOME, Mapping et Contrôleur</h2>
  <ul>
    <li><strong>GPIO préservés</strong> : <code>J1=34</code>, <code>J2=35</code>, <code>J3=32</code>, <code>J4=33</code>, <code>J5=25</code>, <code>J6=26</code> (Wi-Fi/BT désactivés pour ADC2).</li>
    <li><strong>Conditionnement bas-latence</strong> : 1 lecture de stabilisation mux + <strong>Médian-5</strong> (<code>scan_us = 3,02 ms</code> mesuré) + filtre <strong>One Euro</strong> (<code>fc_min = 1,20 Hz</code>, <code>β = 0,08</code>) — éliminant les 160 ms de double filtrage EMA historique.</li>
    <li><strong>Formule exacte (conversion degrés→radians unique)</strong> :
      <code>q_target[i] = clamp(q_home_sim[i] + dir[i] × scale[i] × (delta_deg[cmap[i]] × π/180), lower[i], upper[i])</code>.</li>
    <li><strong>Contrôleur Gazebo optimisé</strong> : <code>ForwardCommandController</code> à 100 Hz, <code>position_proportional_gain = 0,22</code> (éliminant les oscillations de <code>joint_6</code> de 5,90° → 0,078° std et le déphasage de 285,4 ms → 20,0 ms) + deadband <code>0,004 rad</code>.</li>
  </ul>

  {make_table(['Joint URDF', 'GPIO Master', 'Chaîne parent → enfant', 'Axe', 'Limites (rad)', 'Vel / Effort', 'Damp / Fric', 'q_home_sim', 'Dir'], urdf_rows, 15, 'Mapping cinématique validé Master (ESP32) → Slave Virtuel (URDF).', ['10%', '13%', '17%', '9%', '14%', '10%', '10%', '11%', '6%'], small=True)}

  <div class="info-panel">
    <strong>Constats matériels en essai réel sur le bras Master :</strong>
    <code>J3</code> (GPIO32) proche de 3,13 V en pose verticale (débloqué via <code>dir_j3 = -1,0</code>) ;
    <code>J6</code> (GPIO26) à centrer vers ~1,65 V lors de <code>/calibrate_master_zero</code> (ou compenser par <code>zero_offsets_rad[5]</code>) pour exploiter les 180° complets ;
    <code>J4</code> (GPIO33) mesuré à <code>adc = 0</code> (142 mV) — câblage potentiomètre à vérifier physiquement.
  </div>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 11 — GAZEBO AND FEM CO-SIMULATION                             -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch11">Chapitre 11 — Co-Simulation Gazebo Harmonic et FEM 3D</h1>
  <p>
    La simulation couple le moteur rigide <strong>DART (1 ms / 1 kHz)</strong> de Gazebo Harmonic à un solveur <strong>FEM tétraédrique 3D</strong>
    pour le silicone. La propriété physique est strictement séparée : Gazebo gère le bras 6-DOF, les stations, les 3 <code>DetachableJoint</code>
    et l'aiguille rigide (<code>R = 16 mm</code>, 150°, <code>m = 5 g</code>, gravité active) ; <code>/silicone_fem_cosim_node</code> gère le
    maillage volumique incisé (grille <code>16×12×3</code>, <strong>780 tétraèdres P1</strong>, base encastrée <code>z = 70 mm</code>).
  </p>
  {fig_block('09_gazebo_fem_cosimulation.svg', 10, 'Co-simulation bidirectionnelle Gazebo Harmonic (DART 1 kHz) ↔ Solveur FEM 3D tétraédrique (25 Hz).', 80)}

  <h2>11.1 Couplage Unidirectionnel vs Bidirectionnel &amp; Arbre TF2</h2>
  <ul>
    <li><strong>Unidirectionnel (25 Hz)</strong> : Gazebo fournit <code>/suturing/needle_pose</code> → le FEM résout les 3 régimes (indentation élastique, ponction <code>F_puncture = 1,40 N</code>, coupe <code>0,42 N</code>, frottement <code>μ = 0,35</code>) et publie <code>/cosim/reaction_wrench</code> et le maillage déformé.</li>
    <li><strong>Bidirectionnel (1 kHz)</strong> : le FEM publie <code>/cosim/gz/tissue_support_state</code> vers le plugin C++ <code>SiliconeTissueSupportSystem</code> (<code>PreUpdate</code> 1 kHz) qui applique les forces viscoélastiques Kelvin-Voigt (<code>k = 180 N/m</code>, <code>c = 2,0 N·s/m</code>) soutenant physiquement l'aiguille relâchée dans le silicone sous gravité réelle.</li>
    <li><strong>Limites actuelles</strong> : paramètres matériaux provisoires (<code>E = 30 kPa</code>, <code>ν = 0,38</code>, Shore 00-30), absence de fil de suture souple, et RTF = 0,62 en mode GUI complet (0,80 headless).</li>
  </ul>
  {fig_block('16_tf_frames_tree.svg', 11, 'Arbre TF2 complet du bras 6-DOF et des 9 repères chirurgicaux de la plateforme.', 78)}
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 12 — MISSION STATE MACHINE                                    -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch12">Chapitre 12 — Machine à États de la Mission Chirurgicale</h1>
  <p>
    La mission combine le contrôleur déterministe fermé <code>/suturing_mission_controller</code> (<strong>15 étapes + 12 sous-états
    dynamiques</strong> de relâchement physique et re-saisie validés en Gazebo + FEM sur 2 paires en 127,71 s) et la FSM générale à
    <strong>20 états</strong> (<code>/surgisuture_mission_fsm</code>, <code>mission_fsm.yaml</code>) préparant l'intégration Vision AI et
    l'approbation opérateur.
  </p>
  {fig_block('10_mission_state_machine.svg', 12, 'Machine à états : 15 étapes déterministes, 12 sous-états dynamiques FEM et récupération 19_ERROR_RECOVERY.', 82)}
  {make_table(['ID', 'État(s)', 'Entrée', 'Traitement principal', 'Sortie', 'Échec', 'Statut'], mission_rows, 16, 'États de la mission chirurgicale et statut réel d\'implémentation.', ['8%', '17%', '13%', '24%', '14%', '13%', '11%'], small=True)}
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 13 — DASHBOARD AND DIGITAL TWIN INTEGRATION                   -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch13">Chapitre 13 — Intégration Dashboard Externe et Digital Twin Web</h1>
  <p>
    Le Dashboard Web et le Digital Twin 3D étant développés par un autre membre de l'équipe, aucun frontend n'est créé ni modifié.
    Cette architecture définit la passerelle découplée transmettant les états ROS 2 en temps réel <strong>sans impacter la boucle
    critique de téléopération à 100 Hz</strong>.
  </p>
  {fig_block('11_dashboard_integration.svg', 13, 'Passerelle découplée ROS 2 → JSON → WebSocket (20 Hz proposé) → External Dashboard & Web Digital Twin.', 50)}

  <h2>13.1 Topics Sources &amp; Contrat JSON Proposé (<code>dashboard_data_contract.json</code>)</h2>
  <p>
    Topics ROS 2 sources : <code>/master/joint_states</code> (Master calibré), <code>/master_teleop/sync_telemetry</code> (cibles, erreurs,
    RTF, modes), <code>/joint_states</code> (état Gazebo réel), <code>/tf</code> (pose TCP <code>base_link → tool0</code>) et
    <code>/suturing/mission_status</code>. Fréquence initiale proposée : <strong>20 Hz (non mesurée)</strong>, QoS
    <code>BEST_EFFORT / KEEP_LAST(1)</code> sur processus séparé.
  </p>
  <pre class="code-block" style="font-size:6.2pt; line-height:1.15; padding:1.5mm 2.2mm;">{esc(dash_example_json)}</pre>

  <h2>13.2 Paramètres d'Intégration à Valider Conjointement</h2>
  {make_table(['Paramètre', 'Proposition ROS 2 v1.0', 'Point à convenir avec le développeur Dashboard'], dash_agree_rows, 17, 'Contrat d\'intégration réseau et données avec le Dashboard externe.', ['24%', '36%', '40%'], small=True)}
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 14 — BEHAVIOR LEARNING AND DATASET ARCHITECTURE               -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch14">Chapitre 14 — Behavior Learning et Architecture du Dataset</h1>
  <p>
    Le nœud <code>/surgisuture_episode_recorder</code> (<code>surgisuture_learning</code>) enregistre à <strong>20,00 Hz</strong>
    (<code>mean_dt = 49,998 ms</code>, jitter max <code>4,361 ms</code> sur 274 trames validées) sans bloquer la boucle 100 Hz.
    <strong>Le bras Master physique n'intervient que dans la Phase 1 (collecte de démonstrations)</strong> ; dès la Phase 2 (inférence
    autonome supervisée), la politique entraînée remplace le bras Master pour commander directement le Slave.
  </p>
  {fig_block('12_behavior_learning_pipeline.svg', 14, 'Pipeline Behavior Learning en 2 phases : Phase 1 (collecte via Bras Master) → Phase 2 (inférence autonome supervisée sans Bras Master).', 66)}

  <ul>
    <li><strong>Observation (27D)</strong> : <code>q_slave</code> mesuré Gazebo (6D) + pose TCP <code>ee_pose_world</code> (7D) + pose aiguille (7D) + torseur FEM <code>reaction_wrench</code> (6D) + déformation max (1D).</li>
    <li><strong>Action (7D)</strong> : cible Slave <code>slave_target_action_q</code> (6D) + <code>gripper_command</code> (1D). Sans capteur pince, <code>gripper_measured_position</code> reste strictement <code>None</code>.</li>
    <li><strong>Stockage LeRobot v2 (<code>episode_arrays.npz</code> — 15 tableaux)</strong> : <code>timestamp_ns</code>, <code>gazebo_sim_time_ns</code>, <code>observation_state</code>, <code>action</code>, <code>master_observation_q</code>, <code>slave_target_action_q</code>, <code>slave_measured_q</code>, <code>slave_measured_vel</code>, <code>tracking_error_rad</code>, <code>ee_pose_world</code>, <code>needle_pose_world</code>, <code>reaction_wrench_n_nm</code>, <code>max_silicone_deformation_mm</code>, <code>gripper_command</code>, <code>data_valid</code> + <code>trajectory.jsonl</code> + <code>metadata.json</code>.</li>
    <li><strong>Implémenté vs Planifié</strong> : l'enregistrement synchronisé et la segmentation par transitions FSM (<code>SUCCESS</code> / <code>ABORTED</code> / <code>FAILED</code>) sont <strong>implémentés et validés</strong> ; le flux <code>/camera/image_raw</code> et l'entraînement ACT / Diffusion Policy sont <strong>planifiés</strong>.</li>
  </ul>

  <!-- CHAPTER 15 -->
  <div class="chapter">
    <h1 id="ch15">Chapitre 15 — QoS, Latence et Synchronisation</h1>
    <p>
      La maîtrise de la latence repose sur deux choix vérifiés : des files bornées <code>KEEP_LAST(1)</code> sur toute la chaîne de commande
      et l'exécution de <code>/master_teleop_node</code> sur horloge murale (<code>use_sim_time: False</code>) en lisant le temps Gazebo
      depuis <code>/joint_states.header.stamp</code> (50–100 Hz) plutôt que depuis <code>/clock</code> à 1 kHz (qui coûtait ~89% d'un cœur Python).
      Les quatre horloges indépendantes (<code>wall_time_ns</code>, <code>ros_time_ns</code>, <code>gazebo_sim_time_ns</code>,
      <code>esp32_local_us</code>) sont strictement séparées sans soustraction inter-horloges.
    </p>
    {make_table(['Politique QoS', 'Rôle technique', 'Usage effectif dans SURGISUTURE AI'], qos_rows, 18, 'Politiques QoS ROS 2 / DDS et configuration réelle.', ['22%', '34%', '44%'], small=True)}
    {make_table(['Paramètre', 'Objectif cible', 'Mesure réelle constatée', 'Statut'], perf_rows, 19, 'Objectifs d\'ingénierie vs résultats expérimentalement mesurés.', ['23%', '16%', '44%', '17%'], small=True)}
  </div>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 16 — SAFETY AND ERROR HANDLING                                -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch16">Chapitre 16 — Sécurité et Gestion des Erreurs</h1>
  <p>
    La sûreté de fonctionnement distingue les <strong>garde-fous logiciels actuels</strong> (simulation &amp; téléopération) des
    <strong>protections matérielles obligatoires</strong> avant toute mise sous tension du futur bras Slave physique. Un arrêt d'urgence
    logiciel ne remplace jamais une coupure matérielle de l'alimentation des servomoteurs.
  </p>
  {make_table(['Risque / Anomalie', 'Mécanisme implémenté (Simulation / Téléop)', 'Exigence complémentaire (Futur Robot Physique)'], safety_rows, 20, 'Matrice de sécurité actuelle et future.', ['20%', '43%', '37%'], small=True)}

  <h2>16.1 Modes Sûrs (<code>TeleopMode</code>) &amp; <code>JointSafetyGuard</code></h2>
  <p>
    <code>/master_teleop_node</code> gère cinq modes stricts (<code>DISARMED</code>, <code>CALIBRATION</code>, <code>TELEOPERATION</code>,
    <code>PAUSED</code>, <code>SIMULATION_ERROR</code>) avec repli automatique sur perte série (&gt; 250 ms), invalidation calibration ou gel
    de <code>/joint_states</code>. Côté C++, <code>JointSafetyGuard</code> (<code>surgisuture_control</code>) rejette <code>NaN/Inf</code>,
    verrouille l'E-Stop et limite position et vitesse par pas de temps.
  </p>

  <!-- CHAPTER 17 ON NEXT PAGE -->
  <div class="chapter">
    <h1 id="ch17">Chapitre 17 — Architecture Actuelle vs Architecture Future</h1>
    <p>
      Les Figures 15 et 16 séparent explicitement l'<strong>Architecture A</strong> (phase actuelle Hardware-to-Simulation où le bras Master
      sert à valider la chaîne et collecter le dataset Behavior Learning) de l'<strong>Architecture B</strong> (cible finale autonome supervisée
      où <strong>la politique Behavior Learning + Vision AI remplace le bras Master en boucle d'exécution</strong> pour piloter le bras Slave
      physique MG996R + PCA9685, le Master n'étant plus sollicité qu'hors-ligne pour d'éventuelles nouvelles démonstrations).
    </p>
    <h2>17.1 Architecture A — Système Actuel (Étape de Collecte Hardware-to-Simulation)</h2>
    {fig_block('13_arch_a_current_hw_to_sim.svg', 15, 'Architecture A (Actuelle) : Bras Master (étape collecte BL) → ESP32 → Jetson ROS 2 → Slave virtuel Gazebo + Recorder.', 48)}
    <h2>17.2 Architecture B — Système Futur (Autonomie Supervisée par Behavior Learning, Sans Master en Exécution)</h2>
    {fig_block('14_arch_b_future_physical_slave.svg', 16, 'Architecture B (Future) : Politique Behavior Learning + Vision AI → ESP32 Slave → PCA9685 → MG996R (Master hors-ligne uniquement).', 52)}
    {make_table(['Sous-système', 'Architecture A — Actuelle (Collecte BL)', 'Architecture B — Future (Autonomie Supervisée)', 'Statut'], comp_rows, 21, 'Comparaison entre phase actuelle de collecte via Master et architecture cible autonome supervisée.', ['17%', '34%', '35%', '14%'], small=True)}
  </div>
</section>

<!-- ===================================================================== -->
<!-- CHAPTER 18 — VALIDATION AND REMAINING WORK                            -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="ch18">Chapitre 18 — Validation et Travaux Restants</h1>

  <h2>18.1 Fonctionnalités Implémentées et Validées</h2>
  <ul>
    <li><strong>Téléopération temps réel 100 Hz</strong> : validée sur ESP32-WROOM réel (43 901 trames CRC-8 sans erreur, 100,3 Hz, latence logicielle P95 = 7,5–10,3 ms) et Gazebo Harmonic (<code>ForwardCommandController</code>, <code>gain = 0,22</code>, oscillation J6 réduite de 5,90° à 0,078° std, déphasage réduit de 285,4 ms à 20,0 ms).</li>
    <li><strong>Co-simulation chirurgicale complète</strong> : mission 15 étapes + 12 sous-états dynamiques de relâchement physique et re-saisie validée sur 2 paires de suture (127,71 s) avec couplage FEM 3D ↔ Gazebo 1 kHz.</li>
    <li><strong>Enregistrement Behavior Learning</strong> : 20,00 Hz stables, 15 tableaux <code>.npz</code> LeRobot v2, tests unitaires et HIL validés.</li>
  </ul>

  <h2>18.2 Limites Actuelles et Points Matériels Ouverts</h2>
  <ul>
    <li><strong>Prototype Master physique</strong> : <code>J4</code> (GPIO33) mesuré bloqué à <code>adc = 0</code> (142 mV) — vérifier le potentiomètre/câblage ; recentrer mécaniquement <code>J3</code> (GPIO32) et <code>J6</code> (GPIO26) autour de ~1,65 V en pose HOME pour maximiser la course bidirectionnelle.</li>
    <li><strong>RTF simulation complète avec GUI</strong> : 0,62 sur Jetson Orin Nano (0,80 headless) sous charge conjointe Ogre2 + DART 1 ms + FEM 3D.</li>
    <li><strong>Paramètres FEM provisoires</strong> : <code>E = 30 kPa</code>, <code>ν = 0,38</code>, <code>F_puncture = 1,40 N</code> à recalibrer par essais physiques sur silicone réel.</li>
  </ul>

  <h2>18.3 Feuille de Route &amp; Priorités Recommandées</h2>
  <ol>
    <li><strong>Priorité 1 — Finalisation matérielle du Master</strong> : réparer le câblage <code>J4</code>, recentrer <code>J3</code>/<code>J6</code> et mesurer les pentes <code>degPerVolt[i]</code> au rapporteur (commande NVS <code>K,i,dpv</code>).</li>
    <li><strong>Priorité 2 — Passerelle Dashboard WebSocket (20 Hz)</strong> : valider le contrat <code>dashboard_data_contract.json</code> avec le développeur Dashboard et implémenter le nœud découplé <code>/dashboard_ws_bridge</code>.</li>
    <li><strong>Priorité 3 — Vision AI (<code>surgisuture_vision</code>)</strong> : connecter la caméra C920 sur <code>/camera/image_raw</code> et générer dynamiquement <code>/suturing/target_points</code>.</li>
    <li><strong>Priorité 4 — Collecte Dataset via Master &amp; Entraînement Behavior Learning</strong> : collecter les démonstrations expertes via le bras Master (étape transitoire), entraîner et valider la politique ACT / Diffusion Policy puis exposer l'action supervisée <code>ExecuteSuturingStep</code>.</li>
    <li><strong>Priorité 5 — Déploiement Autonome Supervisé sur Bras Slave Physique (Architecture B)</strong> : retirer le bras Master de la boucle d'exécution et déployer la politique apprise + Vision AI sur ESP32 Slave + PCA9685 + MG996R + feedback analogique + arrêt d'urgence matériel indépendant.</li>
  </ol>
</section>

<!-- ===================================================================== -->
<!-- APPENDICES                                                            -->
<!-- ===================================================================== -->
<section class="chapter">
  <h1 id="app">Annexes Techniques</h1>

  <h2>Annexe A — Commandes d'Introspection ROS 2</h2>
  <pre class="code-block">source /opt/ros/jazzy/setup.bash &amp;&amp; source ~/surgisuture_ws/install/setup.bash
ros2 pkg list | grep surgisuture
ros2 node list --no-daemon &amp;&amp; ros2 node info /master_teleop_node
ros2 topic list -t --no-daemon &amp;&amp; ros2 topic info -v /forward_position_controller/commands
ros2 topic hz /joint_states
ros2 service list -t --no-daemon &amp;&amp; ros2 action list -t --no-daemon
ros2 interface show surgisuture_interfaces/msg/JointFeedbackState
ros2 param list /master_teleop_node
ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers {{}}
ros2 service call /controller_manager/list_hardware_interfaces controller_manager_msgs/srv/ListHardwareInterfaces {{}}</pre>

  <h2>Annexe B — Commandes de Lancement de Référence</h2>
  <pre class="code-block"># 1. Téléopération Master physique -> Slave virtuel Gazebo (robot seul)
ros2 launch surgisuture_teleop teleop_gazebo.launch.py sim_mode:=empty serial_port:=/dev/ttyUSB0
# 2. Calibration HOME (immobile) puis armement sécurisé
ros2 service call /calibrate_master_zero std_srvs/srv/Trigger {{}}
ros2 service call /teleop/arm std_srvs/srv/Trigger {{}}
# 3. Environnement complet (Silicone + Aiguille + FEM 3D + Enregistreur 20 Hz)
ros2 launch surgisuture_teleop teleop_gazebo.launch.py sim_mode:=training record_episodes:=true
# 4. Mission autonome déterministe 15 étapes + 12 sous-états FEM
ros2 launch surgisuture_simulation surgical_training.launch.py auto_start:=true use_fem_cosim:=true
# 5. Benchmark latence, erreur de suivi et RTF
ros2 run surgisuture_teleop teleop_benchmark --duration 15 --output reports/live_hw_bench.json</pre>

  <div class="two-col">
    <div>
      <h2>Annexe C — Artefacts &amp; Sources Générés</h2>
      <ul>
        <li><code>docs/ros2_architecture/nodes_inventory.csv</code> (22 nœuds)</li>
        <li><code>docs/ros2_architecture/topics_inventory.csv</code> (36 topics)</li>
        <li><code>docs/ros2_architecture/services_inventory.csv</code> (20 services)</li>
        <li><code>docs/ros2_architecture/actions_inventory.csv</code> (3 actions)</li>
        <li><code>docs/ros2_architecture/interfaces_inventory.json</code></li>
        <li><code>docs/ros2_architecture/dashboard_data_contract.json</code></li>
        <li><code>docs/ros2_architecture/diagrams/*.svg</code> (16 SVG + sources)</li>
        <li><code>docs/ros2_architecture/scripts/*.py</code> &amp; <code>README.md</code></li>
      </ul>
    </div>
    <div>
      <h2>Annexe D — Glossaire Technique</h2>
      <ul>
        <li><strong>ADC1 / ADC2</strong> : Convertisseurs 12-bit ESP32 (ADC2 exige Wi-Fi OFF).</li>
        <li><strong>CDR / DDS / RTPS</strong> : Sérialisation, middleware et protocole OMG Fast DDS.</li>
        <li><strong>DART</strong> : Moteur physique dynamique Gazebo Harmonic (pas 1 ms).</li>
        <li><strong>FEM</strong> : Éléments finis tétraédriques 3D (peau silicone déformable).</li>
        <li><strong>NVS</strong> : Flash persistante ESP32 conservant la calibration HOME.</li>
        <li><strong>One Euro Filter</strong> : Filtre adaptatif bas bruit / faible déphasage.</li>
        <li><strong>RTF</strong> : Real Time Factor Gazebo (1,0 = temps réel exact).</li>
        <li><strong>TCP</strong> : Tool Center Point (<code>tool0</code> entre les mors de la pince).</li>
      </ul>
    </div>
  </div>
</section>

</body>
</html>
'''


def find_anchor_pages(doc) -> dict[str, int]:
    """Extract exact 1-based page numbers for every anchor id from a rendered WeasyPrint Document."""
    found: dict[str, int] = {}
    for page_idx, page in enumerate(doc.pages, start=1):
        for anchor_name in page.anchors.keys():
            if anchor_name not in found:
                found[anchor_name] = page_idx
    return found


def main() -> None:
    # Pass 1: Render draft to discover exact 1-based page number of every chapter anchor
    html_pass1 = build_html()
    doc1 = weasyprint.HTML(string=html_pass1, base_url=DOCS_DIR).render()
    toc_pages = find_anchor_pages(doc1)
    print('Pass 1 anchor pages:', toc_pages)

    # Pass 2: Inject exact TOC page numbers, write editable HTML & compile final PDF
    html_final = build_html(toc_pages=toc_pages)
    with open(HTML_OUT, 'w', encoding='utf-8') as f:
        f.write(html_final)

    doc2 = weasyprint.HTML(HTML_OUT, base_url=DOCS_DIR).render()
    toc_pages_verify = find_anchor_pages(doc2)
    assert toc_pages == toc_pages_verify, f'TOC shift detected: {toc_pages} vs {toc_pages_verify}'
    doc2.write_pdf(PDF_OUT)
    print(f'Generated final PDF: {PDF_OUT} | pages={len(doc2.pages)} | size={os.path.getsize(PDF_OUT):,} bytes')


if __name__ == '__main__':
    main()
