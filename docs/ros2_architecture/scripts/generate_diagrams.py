#!/usr/bin/env python3
"""Generate all 16 SURGISUTURE AI vector architecture diagrams (.dot + .svg).

Visual Identity Palette:
  - Deep Navy:  #12304A
  - Teal:       #0B7E8B
  - Cyan:       #53C6D1
  - Blue Grey:  #647D91
  - Light Bg:   #F4F7FA
  - White:      #FFFFFF

Conventions:
  - Solid edges: implemented & validated connections
  - Dashed edges: planned / future integration connections
"""

from __future__ import annotations

import os
import subprocess
from xml.sax.saxutils import escape

WS = '/home/team/surgisuture_ws'
DIAG_DIR = os.path.join(WS, 'docs', 'ros2_architecture', 'diagrams')
SRC_DIR = os.path.join(DIAG_DIR, 'sources')
os.makedirs(DIAG_DIR, exist_ok=True)
os.makedirs(SRC_DIR, exist_ok=True)

NAVY = '#12304A'
TEAL = '#0B7E8B'
CYAN = '#53C6D1'
BGREY = '#647D91'
LIGHT = '#F4F7FA'
WHITE = '#FFFFFF'
MINT = '#E6F6F7'
SLATE = '#EBF0F5'
AMBER = '#D9822B'
AMBER_BG = '#FFF6EB'

COMMON_DOT_HEADER = f'''
  graph [fontname="Liberation Sans", fontsize=11, bgcolor="{WHITE}", pad="0.22", nodesep="0.38", ranksep="0.52", splines=ortho];
  node  [fontname="Liberation Sans", fontsize=10, style="filled,rounded", shape=box, margin="0.14,0.09", penwidth=1.4];
  edge  [fontname="Liberation Sans", fontsize=8.5, color="{NAVY}", fontcolor="{NAVY}", penwidth=1.3, arrowsize=0.75];
'''


def render_dot(name: str, dot_body: str, splines: str = 'polyline') -> str:
    dot_text = f'digraph "{name}" {{\n' + COMMON_DOT_HEADER.replace('splines=ortho', f'splines={splines}') + dot_body + '\n}\n'
    dot_path = os.path.join(SRC_DIR, f'{name}.dot')
    svg_path = os.path.join(DIAG_DIR, f'{name}.svg')
    with open(dot_path, 'w', encoding='utf-8') as f:
        f.write(dot_text)
    subprocess.run(['dot', '-Tsvg', dot_path, '-o', svg_path], check=True)
    return svg_path


def write_svg(name: str, svg_text: str) -> str:
    svg_path = os.path.join(DIAG_DIR, f'{name}.svg')
    src_path = os.path.join(SRC_DIR, f'{name}.svg.src')
    with open(svg_path, 'w', encoding='utf-8') as f:
        f.write(svg_text)
    with open(src_path, 'w', encoding='utf-8') as f:
        f.write(svg_text)
    return svg_path


# =============================================================================
# Reusable Clean UML Sequence Diagram SVG Generator
# =============================================================================
def build_sequence_svg(
    title: str,
    actors: list[tuple[str, str, str]],  # (id, label, color)
    steps: list[tuple[str, str, str, bool, str]],  # (src, dst, label, dashed, badge)
    width: int = 960,
    row_h: int = 48,
) -> str:
    n = len(actors)
    margin_x = 85
    usable_w = width - 2 * margin_x
    xs = {a[0]: margin_x + (usable_w * i) / max(1, n - 1) for i, a in enumerate(actors)}
    top_y = 58
    box_h = 44
    box_w = min(168, usable_w / max(1, n - 1) - 18) if n > 1 else 160
    start_y = top_y + box_h + 26
    end_y = start_y + len(steps) * row_h + 28
    height = end_y + 42

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}">',
        '<defs>',
        f'  <marker id="arr-solid" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,1 L9,5 L0,9 z" fill="{NAVY}"/></marker>',
        f'  <marker id="arr-teal" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,1 L9,5 L0,9 z" fill="{TEAL}"/></marker>',
        f'  <marker id="arr-dash" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,1 L9,5 L0,9 z" fill="{BGREY}"/></marker>',
        '</defs>',
        f'<rect x="0" y="0" width="{width}" height="{height}" rx="8" fill="{WHITE}" stroke="{SLATE}" stroke-width="1.2"/>',
        f'<rect x="0" y="0" width="{width}" height="38" rx="8" fill="{NAVY}"/>',
        f'<rect x="0" y="24" width="{width}" height="14" fill="{NAVY}"/>',
        f'<text x="{width/2}" y="24" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="13.5" font-weight="bold" fill="{WHITE}">{escape(title)}</text>',
    ]

    # Lifelines & header boxes
    for aid, label, color in actors:
        x = xs[aid]
        parts.append(f'<line x1="{x}" y1="{top_y + box_h}" x2="{x}" y2="{end_y}" stroke="{BGREY}" stroke-width="1.3" stroke-dasharray="5,4"/>')
        parts.append(f'<rect x="{x - box_w/2}" y="{top_y}" width="{box_w}" height="{box_h}" rx="6" fill="{color}" stroke="{NAVY}" stroke-width="1.2"/>')
        lines = label.split('\n')
        if len(lines) == 1:
            parts.append(f'<text x="{x}" y="{top_y + 26}" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="10.5" font-weight="bold" fill="{WHITE}">{escape(lines[0])}</text>')
        else:
            parts.append(f'<text x="{x}" y="{top_y + 19}" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="10" font-weight="bold" fill="{WHITE}">{escape(lines[0])}</text>')
            parts.append(f'<text x="{x}" y="{top_y + 34}" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="9" fill="{LIGHT}">{escape(lines[1])}</text>')
        # Footer pill
        parts.append(f'<rect x="{x - box_w/2}" y="{end_y}" width="{box_w}" height="24" rx="5" fill="{LIGHT}" stroke="{BGREY}" stroke-width="1"/>')
        parts.append(f'<text x="{x}" y="{end_y + 15.5}" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="9" font-weight="bold" fill="{NAVY}">{escape(lines[0])}</text>')

    # Messages
    for idx, (src, dst, label, dashed, badge) in enumerate(steps):
        y = start_y + idx * row_h
        x1, x2 = xs[src], xs[dst]
        if idx % 2 == 1:
            parts.append(f'<rect x="18" y="{y - 22}" width="{width - 36}" height="{row_h - 4}" rx="4" fill="{LIGHT}" opacity="0.55"/>')
        if src == dst:
            # Self-call loop
            parts.append(f'<path d="M {x1} {y-6} L {x1+46} {y-6} L {x1+46} {y+14} L {x1+3} {y+14}" fill="none" stroke="{TEAL}" stroke-width="1.6" marker-end="url(#arr-teal)"/>')
            parts.append(f'<text x="{x1+54}" y="{y+7}" font-family="Liberation Sans, sans-serif" font-size="9.5" fill="{NAVY}">{escape(label)}</text>')
        else:
            stroke = BGREY if dashed else (TEAL if badge in ('FEEDBACK', 'TELEM', 'PUB') else NAVY)
            dash_attr = ' stroke-dasharray="6,4"' if dashed else ''
            marker = 'arr-dash' if dashed else ('arr-teal' if stroke == TEAL else 'arr-solid')
            dx = 6 if x2 > x1 else -6
            parts.append(f'<line x1="{x1}" y1="{y}" x2="{x2 - dx}" y2="{y}" stroke="{stroke}" stroke-width="1.7"{dash_attr} marker-end="url(#{marker})"/>')
            mx = (x1 + x2) / 2
            # Step badge + text
            lbl = f'[{badge}] {label}' if badge else label
            parts.append(f'<text x="{mx}" y="{y - 7}" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="9.5" font-weight="bold" fill="{NAVY}">{escape(lbl)}</text>')

    parts.append('</svg>')
    return '\n'.join(parts)


# =============================================================================
# 1. Global System Architecture (Implemented vs Planned)
# =============================================================================
render_dot('01_global_system_architecture', f'''
  rankdir=LR;
  subgraph cluster_hw {{
    label="Matériel Physique — Étape de Collecte (Behavior Learning)"; style="filled,rounded"; color="{NAVY}"; fillcolor="{SLATE}"; fontcolor="{NAVY}";
    master_arm [label="Bras Master Passif 6-DOF\\n(Interface transitoire de démonstration)\\n6x Potentiomètres 270° (3.3 V)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    esp32 [label="ESP32-WROOM\\nADC 12-bit (GPIO 34,35,32,33,25,26)\\nMedian-5 + One Euro @ 100 Hz\\nNVS HOME + CRC-8", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    cam [label="Caméra Logitech C920\\n(Planifiée / Optionnelle)", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
    master_arm -> esp32 [label="6x Analogique\\n0–3.3 V"];
  }}

  subgraph cluster_jetson {{
    label="NVIDIA Jetson Orin Nano — Middleware ROS 2 Jazzy"; style="filled,rounded"; color="{TEAL}"; fillcolor="{LIGHT}"; fontcolor="{NAVY}";
    teleop [label="surgisuture_teleop\\n/master_teleop_node\\n(100 Hz, 5 modes sûrs)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    mission [label="surgisuture_simulation / mission\\n/suturing_mission_controller\\n/surgisuture_mission_fsm", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    fem [label="Co-Simulation FEM 3D\\n/silicone_fem_cosim_node\\n(25 Hz, 780 tets)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    safety [label="Sécurité & Diagnostics\\n/system_diagnostics_node\\nJointSafetyGuard (C++)", fillcolor="{BGREY}", fontcolor="{WHITE}"];
    recorder [label="Behavior Learning\\n/surgisuture_episode_recorder\\n(20 Hz LeRobot .npz)", fillcolor="{BGREY}", fontcolor="{WHITE}"];
    vision [label="Vision AI (Planifié)\\nsurgisuture_vision\\nSegmentation incision", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
    bl_train [label="Entraînement ACT /\\nDiffusion Policy (Futur)", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
    ws_bridge [label="Dashboard WS Bridge\\n(Planifié — 20 Hz JSON)", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
  }}

  subgraph cluster_sim {{
    label="Simulation Physique — Gazebo Harmonic (DART 1 kHz)"; style="filled,rounded"; color="{NAVY}"; fillcolor="{MINT}"; fontcolor="{NAVY}";
    gz_ctrl [label="gz_ros2_control (100 Hz)\\nForwardCommandController\\nJointTrajectoryController", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    gz_slave [label="Slave Virtuel 6-DOF + Gripper\\nURDF STEP + Aiguille + Silicone\\nPlugin TissueSupport (1 kHz)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    gz_ctrl -> gz_slave [label="DART 1 ms"];
    gz_slave -> gz_ctrl [label="États réels"];
  }}

  subgraph cluster_ext {{
    label="Application Externe (Équipe Dashboard)"; style="filled,rounded"; color="{BGREY}"; fillcolor="{WHITE}"; fontcolor="{NAVY}";
    dash [label="External Web Dashboard\\n& Web Digital Twin", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
  }}

  esp32 -> teleop [label="USB Serial\\n115200 baud\\nT/R CRC-8"];
  teleop -> gz_ctrl [label="/forward_position_controller\\n/commands (100 Hz)"];
  gz_ctrl -> teleop [label="/joint_states\\n(59–100 Hz)"];
  mission -> gz_ctrl [label="Trajectoires 15 étapes"];
  gz_slave -> fem [label="ros_gz_bridge\\n/suturing/needle_pose"];
  fem -> gz_slave [label="/cosim/gz/tissue_support_state\\n(couplage 1 kHz)"];
  fem -> mission [label="/cosim/emergence_state"];
  teleop -> recorder [label="/master_teleop/sync_telemetry"];
  gz_ctrl -> recorder [label="/joint_states"];
  fem -> recorder [label="/cosim/reaction_wrench"];
  mission -> recorder [label="/suturing/fsm/state"];
  recorder -> bl_train [label="Dataset .npz/.jsonl", style=dashed, color="{AMBER}"];
  cam -> vision [label="/camera/image_raw", style=dashed, color="{AMBER}"];
  vision -> mission [label="/suturing/target_points", style=dashed, color="{AMBER}"];
  teleop -> ws_bridge [label="Topics ROS 2", style=dashed, color="{AMBER}"];
  gz_ctrl -> ws_bridge [label="/joint_states", style=dashed, color="{AMBER}"];
  ws_bridge -> dash [label="WebSocket JSON\\n(20 Hz proposé)", style=dashed, color="{AMBER}"];
''', splines='polyline')

# =============================================================================
# 2. ROS 2 Package Architecture (11 Packages)
# =============================================================================
render_dot('02_ros2_package_architecture', f'''
  rankdir=TB;
  ifaces [label="surgisuture_interfaces\\n(CMake | 5 msg, 2 srv, 1 action)\\n[Validé]", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  desc   [label="surgisuture_description\\n(CMake | URDF/Xacro STEP + STLs)\\n[Validé]", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  ctrl   [label="surgisuture_control\\n(C++ | JointSafetyGuard)\\n[Validé tests unitaires]", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  hw     [label="surgisuture_hardware\\n(C++ | POSIX Serial CRC16)\\n[Banc test matériel]", fillcolor="{BGREY}", fontcolor="{WHITE}"];
  teleop [label="surgisuture_teleop\\n(Python | 100 Hz V2 + Safe Modes)\\n[Validé en exécution]", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  sim    [label="surgisuture_simulation\\n(CMake/Py/C++ | Gazebo + FEM 3D)\\n[Validé en exécution]", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  miss   [label="surgisuture_mission\\n(Python | FSM 20 états)\\n[Validé tests unitaires]", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  learn  [label="surgisuture_learning\\n(Python | EpisodeRecorder 20 Hz)\\n[Validé en exécution]", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  bring  [label="surgisuture_bringup\\n(Python | Diagnostics Jetson)\\n[Validé tests unitaires]", fillcolor="{BGREY}", fontcolor="{WHITE}"];
  vis    [label="surgisuture_vision\\n(Python | Squelette Vision AI)\\n[Planifié]", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
  mov    [label="surgisuture_moveit\\n(CMake | Squelette MoveIt 2)\\n[Planifié]", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];

  teleop -> ifaces;
  teleop -> sim;
  sim -> desc;
  sim -> ifaces;
  learn -> ifaces;
  learn -> sim [style=dashed];
  miss -> ifaces;
  hw -> ifaces;
  bring -> ifaces;
  bring -> hw;
  bring -> teleop;
  vis -> ifaces [style=dashed, color="{AMBER}"];
  mov -> desc [style=dashed, color="{AMBER}"];
''', splines='polyline')

# =============================================================================
# 3. Complete ROS 2 Computation Graph (Landscape)
# =============================================================================
render_dot('03_ros2_computation_graph', f'''
  rankdir=LR;
  node [fontsize=8.8];
  edge [fontsize=7.8];

  esp [label="ESP32 Master\\n(/dev/ttyUSB0)", shape=box3d, fillcolor="{NAVY}", fontcolor="{WHITE}"];

  n_teleop [label="/master_teleop_node", shape=ellipse, fillcolor="{TEAL}", fontcolor="{WHITE}"];
  n_bench  [label="/teleop_benchmark_node", shape=ellipse, fillcolor="{BGREY}", fontcolor="{WHITE}"];
  n_fwd    [label="/forward_position_controller\\n(ros2_control 100 Hz)", shape=ellipse, fillcolor="{NAVY}", fontcolor="{WHITE}"];
  n_jtc    [label="/joint_trajectory_controller\\n& /gripper_controller", shape=ellipse, fillcolor="{NAVY}", fontcolor="{WHITE}"];
  n_jsb    [label="/joint_state_broadcaster\\n(Gazebo Slave Réel)", shape=ellipse, fillcolor="{NAVY}", fontcolor="{WHITE}"];
  n_rsp    [label="/robot_state_publisher", shape=ellipse, fillcolor="{BGREY}", fontcolor="{WHITE}"];
  n_bridge [label="/ros_gz_bridge\\n(Gazebo Transport)", shape=ellipse, fillcolor="{NAVY}", fontcolor="{WHITE}"];
  n_attach [label="/needle_attachment_manager", shape=ellipse, fillcolor="{TEAL}", fontcolor="{WHITE}"];
  n_fem    [label="/silicone_fem_cosim_node\\n(FEM 3D 25 Hz)", shape=ellipse, fillcolor="{TEAL}", fontcolor="{WHITE}"];
  n_miss   [label="/suturing_mission_controller\\n(15 étapes + 12 sous-états)", shape=ellipse, fillcolor="{TEAL}", fontcolor="{WHITE}"];
  n_tgt    [label="/suture_target_publisher", shape=ellipse, fillcolor="{BGREY}", fontcolor="{WHITE}"];
  n_tf     [label="/workstation_tf_broadcaster", shape=ellipse, fillcolor="{BGREY}", fontcolor="{WHITE}"];
  n_rec    [label="/surgisuture_episode_recorder\\n(20 Hz LeRobot)", shape=ellipse, fillcolor="{TEAL}", fontcolor="{WHITE}"];
  n_diag   [label="/system_diagnostics_node", shape=ellipse, fillcolor="{BGREY}", fontcolor="{WHITE}"];

  t_fwd   [label="/forward_position_controller/commands", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_jtc   [label="/joint_trajectory_controller/joint_trajectory\\n& /gripper_controller/joint_trajectory", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_js    [label="/joint_states", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_mjs   [label="/master/joint_states", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_sync  [label="/master_teleop/sync_telemetry", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_npose [label="/suturing/needle_pose & attached", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_fem   [label="/cosim/reaction_wrench\\n/cosim/interaction_state\\n/cosim/emergence_state", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_supp  [label="/cosim/gz/tissue_support_state", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_fsm   [label="/suturing/fsm/state\\n& episode_event", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_tgt   [label="/suturing/target_points", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_tf    [label="/tf & /tf_static", shape=box, fillcolor="{MINT}", color="{TEAL}"];
  t_diag  [label="/diagnostics & /safety/heartbeat", shape=box, fillcolor="{SLATE}", color="{BGREY}"];

  esp -> n_teleop [label="USB 100 Hz"];
  n_teleop -> t_fwd -> n_fwd;
  n_teleop -> t_mjs -> n_rec;
  n_teleop -> t_sync -> n_rec;
  t_sync -> n_bench;
  t_mjs -> n_bench;

  n_jsb -> t_js;
  t_js -> n_rsp -> t_tf;
  t_js -> n_teleop;
  t_js -> n_miss;
  t_js -> n_rec;
  t_js -> n_bench;

  n_miss -> t_jtc -> n_jtc;
  n_miss -> t_fsm -> n_rec;
  n_bridge -> n_attach [label="/suturing/gz/needle/*"];
  n_attach -> t_npose;
  t_npose -> n_fem;
  t_npose -> n_miss;
  t_npose -> n_rec;
  t_npose -> n_tf -> t_tf;

  n_fem -> t_fem;
  t_fem -> n_miss;
  t_fem -> n_rec;
  n_fem -> t_supp -> n_bridge;

  n_tgt -> t_tgt;
  t_tgt -> n_tf;
  t_tgt -> n_rec;
  t_tf -> n_rec;
  n_diag -> t_diag;
''', splines='polyline')

# =============================================================================
# 4. Node & Topic Domain Architecture
# =============================================================================
render_dot('04_nodes_topics_communication', f'''
  rankdir=TB;
  subgraph cluster_d1 {{
    label="Domaine 1 — Téléopération Temps Réel (100 Hz)"; style="filled,rounded"; color="{TEAL}"; fillcolor="{MINT}";
    d1_n1 [label="/master_teleop_node", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    d1_t1 [label="/forward_position_controller/commands\\n/master/joint_states\\n/master_teleop/sync_telemetry", shape=note, fillcolor="{WHITE}"];
    d1_n1 -> d1_t1;
  }}
  subgraph cluster_d2 {{
    label="Domaine 2 — Simulation Gazebo & ros2_control (100 Hz / 1 kHz)"; style="filled,rounded"; color="{NAVY}"; fillcolor="{SLATE}";
    d2_n1 [label="/controller_manager + gz_ros2_control\\n/ros_gz_bridge", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    d2_t1 [label="/joint_states (59–100 Hz)\\n/clock (1000 Hz) | /tf | /tf_static", shape=note, fillcolor="{WHITE}"];
    d2_n1 -> d2_t1;
  }}
  subgraph cluster_d3 {{
    label="Domaine 3 — Co-Simulation FEM 3D & Mission (20–25 Hz)"; style="filled,rounded"; color="{TEAL}"; fillcolor="{LIGHT}";
    d3_n1 [label="/silicone_fem_cosim_node\\n/suturing_mission_controller\\n/needle_attachment_manager", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    d3_t1 [label="/cosim/reaction_wrench | /cosim/emergence_state\\n/suturing/needle_pose | /suturing/fsm/state", shape=note, fillcolor="{WHITE}"];
    d3_n1 -> d3_t1;
  }}
  subgraph cluster_d4 {{
    label="Domaine 4 — Enregistrement Learning & Supervision (1–20 Hz)"; style="filled,rounded"; color="{BGREY}"; fillcolor="{LIGHT}";
    d4_n1 [label="/surgisuture_episode_recorder (20 Hz)\\n/system_diagnostics_node (1 Hz)\\n/teleop_benchmark_node", fillcolor="{BGREY}", fontcolor="{WHITE}"];
    d4_t1 [label="/learning/recorder_status\\n/diagnostics | /safety/heartbeat", shape=note, fillcolor="{WHITE}"];
    d4_n1 -> d4_t1;
  }}
  d1_t1 -> d2_n1 [label="Consignes 6-DOF"];
  d2_t1 -> d1_n1 [label="Feedback réel"];
  d2_t1 -> d3_n1 [label="États & poses"];
  d3_t1 -> d2_n1 [label="Trajectoires & support 1 kHz"];
  d1_t1 -> d4_n1 [label="Obs Master & Sync"];
  d2_t1 -> d4_n1 [label="Obs Slave réel"];
  d3_t1 -> d4_n1 [label="FEM & FSM"];
''', splines='polyline')

# =============================================================================
# 5. Service Request-Response Sequence Diagram (Pure Vector SVG)
# =============================================================================
write_svg('05_service_sequence', build_sequence_svg(
    'Séquences des Services ROS 2 — Calibration HOME, Armement Sûr et Transfert Atomique d\'Aiguille',
    [
        ('op', 'Opérateur / CLI\n(Client)', NAVY),
        ('teleop', '/master_teleop_node\n(Serveur)', TEAL),
        ('esp', 'ESP32 Master\n(NVS Flash)', BGREY),
        ('miss', '/suturing_mission\n_controller', TEAL),
        ('att', '/needle_attachment\n_manager', NAVY),
    ],
    [
        ('op', 'teleop', '/calibrate_master_zero (Trigger.Request)', False, 'REQ'),
        ('teleop', 'esp', 'Envoi commande série "C\\n" (mode CALIBRATION)', False, 'UART'),
        ('esp', 'esp', 'Capture 50 trames (0,5 s) + vérif immobilité (ptp < 50 mV) + NVS', False, ''),
        ('esp', 'teleop', 'ACK,CAL_OK,v0..v5,ptp_mv (ou ERR,CAL_MOVED)', True, 'ACK'),
        ('teleop', 'op', 'Trigger.Response(success=True, message="HOME calibrated...")', True, 'RES'),
        ('op', 'teleop', '/teleop/arm (Trigger.Request)', False, 'REQ'),
        ('teleop', 'teleop', 'Pré-vérifs : cal_valid, série fraîche, /joint_states, offset HOME', False, ''),
        ('teleop', 'op', 'Trigger.Response(success=True) -> mode TELEOPERATION + rampe 1.5 s', True, 'RES'),
        ('miss', 'att', '/suturing/needle/attach (SetBool data=True)', False, 'REQ'),
        ('att', 'att', 'Attache link_6 AVANT détachement Zone B (ordre atomique anti-chute)', False, ''),
        ('att', 'miss', 'SetBool.Response(success=True, "owner=gripper")', True, 'RES'),
    ],
    width=980, row_h=44,
))

# =============================================================================
# 6. Action Goal-Feedback-Result Sequence Diagram (Pure Vector SVG)
# =============================================================================
write_svg('06_action_sequence', build_sequence_svg(
    'Séquence d\'Action ROS 2 — FollowJointTrajectory (Implémenté) & ExecuteSuturingStep (Planifié)',
    [
        ('cli', 'Action Client\n(Superviseur / CLI)', NAVY),
        ('srv', 'Action Server\n(JTC / Mission)', TEAL),
        ('ctrl', 'gz_ros2_control\n& DART 1 kHz', NAVY),
        ('fem', '/silicone_fem\n_cosim_node', BGREY),
    ],
    [
        ('cli', 'srv', 'SendGoal(ExecuteSuturingStep / FollowJointTrajectory)', False, 'GOAL'),
        ('srv', 'cli', 'GoalResponse(ACCEPTED) — validation limites & préconditions', True, 'ACCEPT'),
        ('srv', 'ctrl', 'Exécution incrémentale de la trajectoire articulaire', False, 'CMD'),
        ('ctrl', 'fem', 'Mise à jour pose aiguille -> calcul déformation & forces FEM', False, 'STATE'),
        ('srv', 'cli', 'Feedback(current_phase="PENETRATION", progress_ratio=0.45)', True, 'FEEDBACK'),
        ('srv', 'cli', 'Feedback(current_phase="REGRASP_EXTRACTION", progress_ratio=0.85)', True, 'FEEDBACK'),
        ('cli', 'srv', '[Optionnel] CancelGoal() — arrêt opérateur / timeout / collision', True, 'CANCEL'),
        ('srv', 'cli', 'Result(success=True, message="Suture step completed")', True, 'RESULT'),
    ],
    width=960, row_h=48,
))

# =============================================================================
# 7. Master-Slave Teleoperation Sequence Diagram (Pure Vector SVG)
# =============================================================================
write_svg('07_teleop_sequence', build_sequence_svg(
    'Chaîne Temps Réel de Téléopération Master Physique -> Slave Virtuel Gazebo (100 Hz)',
    [
        ('pot', '6x Potentiomètres\nMaster (GPIO)', NAVY),
        ('esp', 'ESP32-WROOM\n(100 Hz V2)', TEAL),
        ('ros', '/master_teleop\n_node (Jetson)', TEAL),
        ('gzc', 'ForwardCommand\nController (100 Hz)', NAVY),
        ('sim', 'Gazebo Slave\n(DART 1 ms)', BGREY),
    ],
    [
        ('pot', 'esp', '6 tensions analogiques 0–3.3 V (scan 6 axes = 3,02 ms)', False, 'ADC'),
        ('esp', 'esp', 'Median-5 -> (V - zeroVolts)*dpv -> Filtre One Euro (fc=1.2 Hz, β=0.08)', False, ''),
        ('esp', 'ros', 'Trame USB 115200 : T,seq,us,a1..a6,cal,flags*CRC8 (100 Hz, ~5.2 ms)', False, 'UART'),
        ('ros', 'ros', 'Vidange RX -> Vérif CRC-8 -> q_target = q_home + dir*scale*deg2rad -> deadband 0.004 rad', False, ''),
        ('ros', 'gzc', '/forward_position_controller/commands (Float64MultiArray, QoS depth=1)', False, 'PUB'),
        ('gzc', 'sim', 'Servo vitesse DART (position_proportional_gain = 0.22, pas 1 ms)', False, 'DART'),
        ('sim', 'ros', '/joint_states (positions & vitesses réelles simulées, 59–100 Hz)', True, 'FEEDBACK'),
        ('ros', 'ros', 'Calcul tracking_error = q_target - q_actual -> /master_teleop/sync_telemetry (50 Hz)', False, 'TELEM'),
    ],
    width=980, row_h=48,
))

# =============================================================================
# 8. DDS - RTPS - UDP - IP Protocol Stack Diagram (Pure Vector SVG)
# =============================================================================
def build_protocol_stack_svg() -> str:
    w, h = 960, 440
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}">',
        f'<rect x="0" y="0" width="{w}" height="{h}" rx="8" fill="{WHITE}" stroke="{SLATE}" stroke-width="1.2"/>',
        f'<rect x="0" y="0" width="{w}" height="38" rx="8" fill="{NAVY}"/>',
        f'<rect x="0" y="24" width="{w}" height="14" fill="{NAVY}"/>',
        f'<text x="{w/2}" y="24" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="13.5" font-weight="bold" fill="{WHITE}">Pile Protocolaire &amp; Interfaces de Communication — SURGISUTURE AI</text>',
    ]
    # 3 Columns: Embedded (left), ROS 2 DDS Stack (center), Simulation & Web Bridges (right)
    cols = [
        (24, 240, 'Interfaces Matérielles & Série', [
            ('Couche Applicative ESP32', 'Trames ASCII T/R + CRC-8 (100 Hz)\\nCommandes C, S, D, F50/F100', NAVY, WHITE),
            ('Liaison Série UART / USB', 'CP210x /dev/ttyUSB0 — 115200 8N1\\n(~6.0 kB/s, 52% bande passante)', TEAL, WHITE),
            ('Conversion Analogique-Num.', 'ESP32 SAR ADC 12-bit, attén. 11 dB\\nADC1 (34,35,32,33) + ADC2 (25,26)', BGREY, WHITE),
            ('Signaux Électriques', '6x Diviseurs potentiométriques\\n0.0 V – 3.3 V (Wi-Fi/BT OFF)', SLATE, NAVY),
        ]),
        (292, 376, 'Pile Middleware ROS 2 Jazzy (Jetson)', [
            ('Application ROS 2 (rclpy / rclcpp)', 'Nœuds SURGISUTURE (Topics, Services, Actions, TF2)', NAVY, WHITE),
            ('ROS Middleware Interface (RMW)', 'rmw_fastrtps_cpp — Abstraction QoS (RELIABLE / KEEP_LAST)', TEAL, WHITE),
            ('DDS (eProsima Fast DDS)', 'Découverte dynamique, DataWriters/DataReaders, sérialisation CDR', TEAL, WHITE),
            ('RTPS (Real-Time Publish-Subscribe)', 'Protocole filaire OMG RTPS (fiabilité, fragmentation, heartbeat)', BGREY, WHITE),
            ('Transport UDP / IPv4 / SHM', 'Sockets UDP loopback (127.0.0.1) + Mémoire partagée intra-Jetson', SLATE, NAVY),
        ]),
        (696, 240, 'Passerelles Simu & Externe', [
            ('Gazebo Transport (Protobuf)', 'Topics /clock, /model/.../pose\\nPlugin C++ TissueSupport (1 kHz)', NAVY, WHITE),
            ('ros_gz_bridge (C++)', 'Traduction DDS <-> ZeroMQ/Protobuf\\n(ros_gz_bridge.yaml)', TEAL, WHITE),
            ('Bridge FEM Interne (ROS 2)', 'Couplage 25 Hz FEM <-> 1 kHz DART\\n(/cosim/gz/tissue_support_state)', BGREY, WHITE),
            ('WebSocket JSON (Planifié)', 'RFC 6455 sur TCP/IP (20 Hz proposé)\\nJetson -> Dashboard & Digital Twin', AMBER_BG, NAVY),
        ]),
    ]
    for cx, cw, ctitle, layers in cols:
        parts.append(f'<rect x="{cx}" y="54" width="{cw}" height="364" rx="7" fill="{LIGHT}" stroke="{BGREY}" stroke-width="1.2"/>')
        parts.append(f'<text x="{cx + cw/2}" y="76" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="11" font-weight="bold" fill="{NAVY}">{escape(ctitle)}</text>')
        n = len(layers)
        lh = (316 - (n - 1) * 10) / n
        for i, (lt, desc, bg, fg) in enumerate(layers):
            ly = 90 + i * (lh + 10)
            dash = ' stroke-dasharray="5,3"' if bg == AMBER_BG else ''
            stroke = AMBER if bg == AMBER_BG else NAVY
            parts.append(f'<rect x="{cx + 12}" y="{ly}" width="{cw - 24}" height="{lh}" rx="5" fill="{bg}" stroke="{stroke}" stroke-width="1.1"{dash}/>')
            parts.append(f'<text x="{cx + cw/2}" y="{ly + 19}" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="9.8" font-weight="bold" fill="{fg}">{escape(lt)}</text>')
            dlines = desc.split('\\n')
            for j, dl in enumerate(dlines):
                parts.append(f'<text x="{cx + cw/2}" y="{ly + 35 + j*13}" text-anchor="middle" font-family="Liberation Sans, sans-serif" font-size="8.4" fill="{fg}">{escape(dl)}</text>')

    # Connecting horizontal arrows between columns
    for y_arr in (128, 225):
        parts.append(f'<line x1="264" y1="{y_arr}" x2="290" y2="{y_arr}" stroke="{NAVY}" stroke-width="2"/>')
        parts.append(f'<line x1="668" y1="{y_arr}" x2="694" y2="{y_arr}" stroke="{NAVY}" stroke-width="2"/>')
    parts.append('</svg>')
    return '\n'.join(parts)

write_svg('08_dds_rtps_udp_protocol_stack', build_protocol_stack_svg())

# =============================================================================
# 9. Gazebo - FEM Bidirectional Co-Simulation Architecture
# =============================================================================
render_dot('09_gazebo_fem_cosimulation', f'''
  rankdir=LR;
  subgraph cluster_gz {{
    label="Gazebo Harmonic — Propriétaire Dynamique Rigide (DART 1 kHz)"; style="filled,rounded"; color="{NAVY}"; fillcolor="{SLATE}";
    arm [label="Bras Slave 6-DOF + Gripper\\n(gz_ros2_control 100 Hz)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    needle [label="Aiguille Chirurgicale Courbée\\nR = 16 mm, arc 150°, m = 5 g\\n(6 capsules collision + gravité)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    detach [label="3x Plugins DetachableJoint\\nZone B Holder | Gripper | Zone D", fillcolor="{BGREY}", fontcolor="{WHITE}"];
    plug [label="Plugin C++ 1 kHz PreUpdate\\nSiliconeTissueSupportSystem\\n(Kelvin-Voigt élastoplastique)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    arm -> detach -> needle [label="Prise physique"];
    plug -> needle [label="Wrench support canal\\n(k=180 N/m, c=2.0 N·s/m)"];
  }}

  bridge [label="/ros_gz_bridge\\n& /needle_attachment_manager", fillcolor="{BGREY}", fontcolor="{WHITE}"];

  subgraph cluster_fem {{
    label="Solveur FEM 3D — Propriétaire Silicone Déformable (25 Hz)"; style="filled,rounded"; color="{TEAL}"; fillcolor="{MINT}";
    solver [label="/silicone_fem_cosim_node\\nSiliconeFEMEngine\\n16×12×3 grille (780 tets P1)\\nE=30 kPa, ν=0.38 (provisoire)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    regimes [label="Modèle 3 Régimes :\\n1. Indentation élastique (F < 1.40 N)\\n2. Puncture & Coupe (F_cut = 0.42 N)\\n3. Frottement Coulomb (μ = 0.35) & Sortie", shape=note, fillcolor="{WHITE}"];
    solver -> regimes [style=dotted, arrowhead=none];
  }}

  rviz [label="RViz2 / EpisodeRecorder\\n/cosim/deformed_silicone_mesh\\n/cosim/reaction_wrench", fillcolor="{WHITE}", color="{BGREY}"];

  needle -> bridge [label="/model/surgical_needle/pose"];
  bridge -> solver [label="/suturing/needle_pose (20 Hz)"];
  solver -> bridge [label="/cosim/gz/tissue_support_state (25 Hz)"];
  bridge -> plug [label="Gazebo Transport\\nCouplage bidirectionnel"];
  solver -> rviz [label="Wrench 6 axes + Maillage déformé\\n+ /cosim/emergence_state"];
''', splines='polyline')

# =============================================================================
# 10. Mission State Machine (15 Stages + 12 Dynamic Release/Regrasp Substates)
# =============================================================================
render_dot('10_mission_state_machine', f'''
  rankdir=TB;
  node [fontsize=8.8];
  subgraph cluster_main {{
    label="Contrôleur Déterministe 15 Étapes (suturing_mission_controller.py — Validé en Gazebo + FEM)"; style="filled,rounded"; color="{NAVY}"; fillcolor="{LIGHT}";
    s01 [label="01 GO_HOME\\n(Zone A)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    s02 [label="02 APPROACH_HOLDER\\n03 ALIGN_GRIPPER", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    s04 [label="04 GRASP_NEEDLE\\n05 VERIFY_GRASP", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    s06 [label="06 RETRACT_HOLDER\\n07 APPROACH_SILICONE\\n08 ALIGN_FIRST_PAIR", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    s09 [label="09 EXECUTE_FIRST_SUTURE_PAIR\\n(12 sous-états FEM)", fillcolor="{NAVY}", fontcolor="{WHITE}", penwidth=2.2];
    s10 [label="10 VERIFY_RESULT\\n11 REPOSITION_NEEDLE (Zone D)\\n12 VERIFY_NEW_GRASP", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    s13 [label="13 EXECUTE_NEXT_SUTURE_PAIR\\n(12 sous-états FEM)", fillcolor="{NAVY}", fontcolor="{WHITE}", penwidth=2.2];
    s14 [label="14 DEPOSIT_NEEDLE (Zone B)\\n15 RETURN_HOME (Zone A)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    err [label="19 ERROR_RECOVERY\\n(/suturing/mission/abort\\nou timeout / collision)", fillcolor="{AMBER_BG}", color="{AMBER}", fontcolor="{NAVY}"];

    s01 -> s02 -> s04 -> s06 -> s09 -> s10 -> s13 -> s14;
    s09 -> err [style=dashed, color="{AMBER}", label="Échec/Abort"];
    s13 -> err [style=dashed, color="{AMBER}"];
    err -> s01 [style=dashed, label="/suturing/fsm/recover"];
  }}

  subgraph cluster_sub {{
    label="12 Sous-États Dynamiques de Relâchement & Re-Saisie (Étapes 09 & 13)"; style="filled,rounded"; color="{TEAL}"; fillcolor="{MINT}";
    u1 [label="1. NEEDLE_INSERTION\\n2. NEEDLE_ROTATION", fillcolor="{WHITE}", color="{TEAL}"];
    u2 [label="3. DETECT_TIP_EMERGENCE\\n(FEM z_tip >= +5.5 mm)\\n4. VERIFY_REGRASP_FEASIBILITY", fillcolor="{WHITE}", color="{TEAL}"];
    u3 [label="5. RELEASE_NEEDLE (libre + support FEM)\\n6. RETRACT_GRIPPER", fillcolor="{WHITE}", color="{TEAL}"];
    u4 [label="7. PLAN_REGRASP (IK dynamique)\\n8. APPROACH_EXIT_SIDE", fillcolor="{WHITE}", color="{TEAL}"];
    u5 [label="9. REGRASP_NEEDLE (nouveau T_ee_ndl)\\n10. VERIFY_GRASP", fillcolor="{WHITE}", color="{TEAL}"];
    u6 [label="11. PULL_NEEDLE_THROUGH\\n12. VERIFY_PAIR_COMPLETION", fillcolor="{WHITE}", color="{TEAL}"];
    u1 -> u2 -> u3 -> u4 -> u5 -> u6;
  }}

  s09 -> u1 [style=dotted, color="{TEAL}", label="Pipeline 12 sous-états"];
''', splines='polyline')

# =============================================================================
# 11. Dashboard & Web Digital Twin Integration Architecture
# =============================================================================
render_dot('11_dashboard_integration', f'''
  rankdir=LR;
  subgraph cluster_rt {{
    label="Boucle Critique Téléopération (100 Hz — Isolée)"; style="filled,rounded"; color="{NAVY}"; fillcolor="{SLATE}";
    t_in [label="Topics ROS 2 Existants :\\n/master/joint_states (100 Hz)\\n/joint_states (59–100 Hz)\\n/master_teleop/sync_telemetry (50 Hz)\\n/tf (base_link -> tool0)\\n/suturing/mission_status", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  }}

  subgraph cluster_br {{
    label="Passerelle Découplée (Planifiée — Sur Jetson)"; style="filled,rounded"; color="{AMBER}"; fillcolor="{AMBER_BG}";
    sub [label="ROS 2 Subscriber Bridge\\nQoS BEST_EFFORT / KEEP_LAST(1)\\nSous-échantillonnage 20 Hz (proposé)", fillcolor="{WHITE}", color="{AMBER}", style="filled,rounded,dashed"];
    ser [label="Sérialisation JSON\\nContrat dashboard_data_contract.json\\n(rad, 4 horloges, validité)", fillcolor="{WHITE}", color="{AMBER}", style="filled,rounded,dashed"];
    ws  [label="Serveur WebSocket (RFC 6455)\\nws://<JETSON_IP>:8765/ws/...\\n(Port/Auth à convenir)", fillcolor="{WHITE}", color="{AMBER}", style="filled,rounded,dashed"];
    sub -> ser -> ws;
  }}

  subgraph cluster_web {{
    label="External Dashboard (Développé par un autre membre)"; style="filled,rounded"; color="{TEAL}"; fillcolor="{MINT}";
    ui  [label="Interface Web Supervision\\nCourbes erreurs, RTF, modes sûrs", fillcolor="{TEAL}", fontcolor="{WHITE}", style="filled,rounded,dashed"];
    dt  [label="Web Digital Twin 3D\\nAnimation URDF 6-DOF temps réel", fillcolor="{TEAL}", fontcolor="{WHITE}", style="filled,rounded,dashed"];
  }}

  t_in -> sub [label="Lecture seule\\n(sans blocage)", style=dashed, color="{AMBER}"];
  ws -> ui [label="JSON @ 20 Hz\\n(proposé)", style=dashed, color="{AMBER}"];
  ws -> dt [label="q_master & q_slave_actual", style=dashed, color="{AMBER}"];
''', splines='polyline')

# =============================================================================
# 12. Behavior Learning & Dataset Pipeline
# =============================================================================
render_dot('12_behavior_learning_pipeline', f'''
  rankdir=LR;
  subgraph cluster_p1 {{
    label="Phase 1 — Collecte via Bras Master (Étape transitoire)"; style="filled,rounded"; color="{NAVY}"; fillcolor="{SLATE}";
    demo [label="Démonstrations Humaines\\nBras Master 6-DOF (ESP32)\\n→ Slave Gazebo + FEM 3D", fillcolor="{NAVY}", fontcolor="{WHITE}"];
    rec [label="/surgisuture_episode_recorder\\nSynchronisation 20 Hz\\n[Validé — 274 trames/ép.]", fillcolor="{TEAL}", fontcolor="{WHITE}"];
    fmt [label="Dataset LeRobot v2\\n• trajectory.jsonl\\n• episode_arrays.npz (15 tabl.)\\n• metadata.json", fillcolor="{MINT}", color="{TEAL}"];
    demo -> rec [label="15 topics ROS 2"];
    rec -> fmt [label="Export fin d'épisode"];
  }}
  subgraph cluster_p2 {{
    label="Phase 2 — Autonomie Supervisée (Sans Bras Master en exécution)"; style="filled,rounded"; color="{AMBER}"; fillcolor="{AMBER_BG}";
    train [label="Entraînement Politiques (Futur)\\nBehavior Cloning / ACT /\\nDiffusion Policy", fillcolor="{WHITE}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
    inf [label="Inférence Autonome Supervisée\\nVision AI + Politique → Slave\\n(Bras Master retiré de la boucle)", fillcolor="{WHITE}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
    train -> inf [style=dashed, color="{AMBER}", label="Modèle validé"];
  }}
  fmt -> train [label="Après validation\\ncollecte", style=dashed, color="{AMBER}"];
''', splines='polyline')

# =============================================================================
# 13. Architecture A — Current Hardware-to-Simulation System
# =============================================================================
render_dot('13_arch_a_current_hw_to_sim', f'''
  rankdir=LR;
  a1 [label="Bras Master Physique\\n(Étape collecte BL)\\n6x Potentiomètres", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  a2 [label="ESP32-WROOM Master\\n100 Hz One Euro + CRC-8", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  a3 [label="Jetson Orin Nano\\nROS 2 Jazzy\\n/master_teleop_node", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  a4 [label="Gazebo Harmonic\\nSlave Virtuel 6-DOF\\n(ForwardPos 100 Hz)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  a5 [label="Co-Sim FEM 3D\\n& Episode Recorder 20 Hz\\n(Dataset Behavior Learning)", fillcolor="{BGREY}", fontcolor="{WHITE}"];
  a6 [label="External Dashboard\\n(WebSocket 20 Hz planifié)", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];

  a1 -> a2 [label="Analogique"];
  a2 -> a3 [label="USB 115200"];
  a3 -> a4 [label="100 Hz"];
  a4 -> a3 [label="/joint_states"];
  a4 -> a5 [label="Poses & états"];
  a3 -> a5 [label="Obs Master"];
  a3 -> a6 [label="Planifié", style=dashed, color="{AMBER}"];
''', splines='polyline')

# =============================================================================
# 14. Architecture B — Future Autonomous Supervised System (Post-Master BL)
# =============================================================================
render_dot('14_arch_b_future_physical_slave', f'''
  rankdir=LR;
  subgraph cluster_offline {{
    label="Hors-ligne (Collecte uniquement)"; style="filled,rounded,dashed"; color="{BGREY}"; fillcolor="{SLATE}";
    b_master [label="Bras Master + ESP32\\n(Utilisé uniquement en\\ncollecte / fine-tuning BL)", fillcolor="{BGREY}", fontcolor="{WHITE}", style="filled,rounded,dashed"];
  }}
  b_vis [label="Vision AI (Futur)\\nCaméra C920 / RGB-D\\nIncision & Aiguille", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
  b_jetson [label="Jetson Orin Nano (ROS 2)\\nInférence Behavior Learning\\n(ACT / Diffusion Policy)\\n+ SafetyGuard + Supervision", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  b_esp [label="ESP32 Slave (Futur)\\nCRC16 + Watchdog + E-Stop", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
  b_pca [label="PCA9685 PWM (Futur)\\n16 ch 50 Hz (600–2400 µs)", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
  b_slave [label="Bras Slave Physique (Futur)\\n6x MG996R + Feedback Analog.\\n+ Gripper MG996R 360°", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];
  b_dt [label="Digital Twin Gazebo\\n& Web Dashboard", fillcolor="{AMBER_BG}", color="{AMBER}", style="filled,rounded,dashed", fontcolor="{NAVY}"];

  b_master -> b_jetson [label="Dataset BL\\n(hors-ligne)", style=dashed, color="{BGREY}"];
  b_vis -> b_jetson [label="Observations visuelles", style=dashed, color="{AMBER}"];
  b_jetson -> b_esp [label="Actions autonomes\\nsupervisées (Futur)", style=dashed, color="{AMBER}"];
  b_esp -> b_pca [label="I2C 400 kHz", style=dashed, color="{AMBER}"];
  b_pca -> b_slave [label="PWM 50 Hz", style=dashed, color="{AMBER}"];
  b_slave -> b_esp [label="Feedback analog.\\nMG996R (Futur)", style=dashed, color="{AMBER}"];
  b_esp -> b_jetson [label="JointFeedbackState", style=dashed, color="{AMBER}"];
  b_jetson -> b_dt [label="Sync Digital Twin\\n& WebSocket", style=dashed, color="{AMBER}"];
''', splines='polyline')

# =============================================================================
# 15. ESP32 V2 Master Acquisition & Filtering Subsystem
# =============================================================================
render_dot('15_master_acquisition_subsystems', f'''
  rankdir=LR;
  g [label="GPIO Préservés :\\nJ1=34 (ADC1_6) | J2=35 (ADC1_7)\\nJ3=32 (ADC1_4) | J4=33 (ADC1_5)\\nJ5=25 (ADC2_8) | J6=26 (ADC2_9)\\n(Wi-Fi & BT désactivés)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  adc [label="Acquisition 12-bit (11 dB)\\n1 dummy read + Median-of-5\\nDurée mesurée : 3,02 ms", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  cal [label="Calibration HOME (NVS)\\n(V - zeroVolts[i]) * dpv[i]\\nVérif immobilité < 50 mV", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  oef [label="Filtre One Euro (par axe)\\nfc_min = 1.20 Hz | β = 0.08\\nBruit stat. < 0.40° (J1,J2,J5)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  tx [label="Trame Série 115200 baud\\nT @ 100 Hz (~60 B, CRC-8)\\nR @ 10 Hz (ADC, mV, scan_us)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  g -> adc -> cal -> oef -> tx;
''', splines='polyline')

# =============================================================================
# 16. Audited TF2 Coordinate Frame Tree
# =============================================================================
render_dot('16_tf_frames_tree', f'''
  rankdir=TB;
  w [label="world", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  b [label="base_link", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  l1 [label="link_1 (J1: Z)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  l2 [label="link_2 (J2: Y)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  l3 [label="link_3 (J3: Y)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  l4 [label="link_4 (J4: X)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  l5 [label="link_5 (J5: Y)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  l6 [label="link_6 (J6: X)", fillcolor="{TEAL}", fontcolor="{WHITE}"];
  gl [label="gripper_link\\n(statique x=80.22 mm)", fillcolor="{MINT}", color="{TEAL}"];
  t0 [label="tool0 (TCP)\\n(statique x=122.22 mm)", fillcolor="{NAVY}", fontcolor="{WHITE}"];
  gf [label="gripper_left/right\\n_finger_link", fillcolor="{SLATE}", color="{BGREY}"];

  nh [label="needle_holder_frame\\n(Zone B, statique)", fillcolor="{MINT}", color="{TEAL}"];
  ng [label="needle_grasp_frame\\n(statique)", fillcolor="{MINT}", color="{TEAL}"];
  nr [label="needle_reposition_frame\\n(Zone D, statique)", fillcolor="{MINT}", color="{TEAL}"];
  sf [label="silicone_frame\\n(Zone C z=80 mm, statique)", fillcolor="{MINT}", color="{TEAL}"];
  inc [label="incision_frame\\n(statique)", fillcolor="{MINT}", color="{TEAL}"];
  st [label="suture_target_frame\\n(dynamique 20 Hz)", fillcolor="{BGREY}", fontcolor="{WHITE}"];
  nf [label="needle_frame\\n(dynamique 20 Hz)", fillcolor="{BGREY}", fontcolor="{WHITE}"];
  nt [label="needle_tip_frame\\n(statique sur needle_frame)", fillcolor="{MINT}", color="{TEAL}"];

  w -> b [label="base_fixed_joint"];
  b -> l1 -> l2 -> l3 -> l4 -> l5 -> l6;
  l6 -> gl; l6 -> t0; l6 -> gf;
  b -> nh -> ng;
  b -> nr;
  b -> sf -> inc;
  b -> st;
  b -> nf -> nt;
''', splines='polyline')

print('Generated all 16 SVG diagrams in', DIAG_DIR)
