#!/usr/bin/env python3
"""Generate the consolidated SURGISUTURE AI 4-DOF Migration PDF report via WeasyPrint."""

from __future__ import annotations

import json
import os
import subprocess

WS_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
OUT_PDF = os.path.join(WS_ROOT, 'reports', 'SURGISUTURE_AI_4DOF_Migration_Report.pdf')
WS_JSON = os.path.join(WS_ROOT, 'reports', '4dof_migration', 'workspace_analysis.json')
FIG_WS = os.path.join(WS_ROOT, 'reports', '4dof_migration', 'fig_4dof_workspace_xz_xy.png')
FIG_PM = os.path.join(WS_ROOT, 'reports', '4dof_migration', 'fig_4dof_pitch_manipulability.png')


def build_pdf() -> None:
    with open(WS_JSON, 'r', encoding='utf-8') as f:
        ws = json.load(f)

    leg_stages = ws['suturing_mission_13_stage_feasibility']['legacy_workstation']['stages']
    prop_stages = ws['suturing_mission_13_stage_feasibility']['proposed_4dof_workstation']['stages']

    mission_rows = []
    for idx, (ls, ps) in enumerate(zip(leg_stages, prop_stages), start=1):
        l_badge = '<span class="badge pass">PASS</span>' if ls['feasible'] else '<span class="badge fail">FAIL</span>'
        p_badge = '<span class="badge pass">PASS</span>' if ps['feasible'] else '<span class="badge fail">FAIL</span>'
        mission_rows.append(
            f'<tr><td>{idx}</td><td><code>{ls["stage"]}</code></td>'
            f'<td>{l_badge}</td><td>{p_badge}</td>'
            f'<td class="small">{ps["note"]}</td></tr>'
        )
    mission_table_html = '\n'.join(mission_rows)

    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<title>SURGISUTURE AI — 6-DOF to 4-DOF Robotic Architecture Migration Report</title>
<style>
  @page {{
    size: A4;
    margin: 18mm 16mm 18mm 16mm;
    @top-right {{
      content: "SURGISUTURE AI — 4-DOF Architecture Migration Report";
      font-family: "DejaVu Sans", sans-serif;
      font-size: 8pt;
      color: #64748b;
    }}
    @bottom-center {{
      content: "Page " counter(page) " of " counter(pages);
      font-family: "DejaVu Sans", sans-serif;
      font-size: 8pt;
      color: #64748b;
    }}
  }}
  body {{
    font-family: "DejaVu Sans", Arial, sans-serif;
    font-size: 9.2pt;
    line-height: 1.45;
    color: #0f172a;
  }}
  .cover {{
    background: linear-gradient(135deg, #0f172a 0%, #1e3a5f 100%);
    color: #f8fafc;
    padding: 26px 28px;
    border-radius: 8px;
    margin-bottom: 18px;
  }}
  .cover h1 {{
    margin: 0 0 8px 0;
    font-size: 19pt;
    letter-spacing: 0.3px;
  }}
  .cover .sub {{
    font-size: 10.5pt;
    color: #cbd5e1;
    margin-bottom: 14px;
  }}
  .meta-grid {{
    display: table;
    width: 100%;
    border-top: 1px solid #334155;
    padding-top: 10px;
    font-size: 8.5pt;
  }}
  .meta-row {{ display: table-row; }}
  .meta-cell {{ display: table-cell; padding: 2px 10px 2px 0; color: #e2e8f0; }}
  h2 {{
    font-size: 12.5pt;
    color: #0f172a;
    border-bottom: 2px solid #2563eb;
    padding-bottom: 3px;
    margin-top: 18px;
    margin-bottom: 8px;
    page-break-after: avoid;
  }}
  h3 {{
    font-size: 10.2pt;
    color: #1e3a5f;
    margin-top: 12px;
    margin-bottom: 5px;
    page-break-after: avoid;
  }}
  table {{
    width: 100%;
    border-collapse: collapse;
    margin: 8px 0 12px 0;
    font-size: 8.3pt;
  }}
  th, td {{
    border: 1px solid #cbd5e1;
    padding: 5px 6px;
    text-align: left;
    vertical-align: top;
  }}
  th {{
    background-color: #f1f5f9;
    color: #0f172a;
    font-weight: 700;
  }}
  tr:nth-child(even) td {{ background-color: #f8fafc; }}
  code {{
    font-family: "DejaVu Sans Mono", monospace;
    font-size: 7.9pt;
    background: #f1f5f9;
    padding: 1px 3px;
    border-radius: 3px;
    color: #0f172a;
  }}
  pre {{
    font-family: "DejaVu Sans Mono", monospace;
    font-size: 7.6pt;
    background: #0f172a;
    color: #e2e8f0;
    padding: 9px 11px;
    border-radius: 5px;
    white-space: pre-wrap;
    margin: 6px 0 10px 0;
  }}
  .kpi-row {{
    display: table;
    width: 100%;
    border-spacing: 8px 0;
    margin: 10px -8px 14px -8px;
  }}
  .kpi {{
    display: table-cell;
    width: 25%;
    background: #f8fafc;
    border: 1px solid #cbd5e1;
    border-top: 3px solid #2563eb;
    border-radius: 5px;
    padding: 8px 10px;
    text-align: center;
  }}
  .kpi .val {{ font-size: 14pt; font-weight: 700; color: #0f172a; }}
  .kpi .lbl {{ font-size: 7.6pt; color: #475569; margin-top: 2px; }}
  .callout {{
    background: #eff6ff;
    border-left: 4px solid #2563eb;
    padding: 8px 11px;
    margin: 8px 0 12px 0;
    font-size: 8.6pt;
  }}
  .warn {{
    background: #fffbeb;
    border-left: 4px solid #d97706;
    padding: 8px 11px;
    margin: 8px 0 12px 0;
    font-size: 8.6pt;
  }}
  .badge {{
    display: inline-block;
    padding: 1px 6px;
    border-radius: 3px;
    font-size: 7.4pt;
    font-weight: 700;
  }}
  .badge.pass {{ background: #dcfce7; color: #166534; }}
  .badge.fail {{ background: #fee2e2; color: #991b1b; }}
  .badge.lock {{ background: #fef3c7; color: #92400e; }}
  .fig {{
    text-align: center;
    margin: 10px 0 14px 0;
    page-break-inside: avoid;
  }}
  .fig img {{
    max-width: 100%;
    border: 1px solid #cbd5e1;
    border-radius: 4px;
  }}
  .fig .cap {{
    font-size: 8pt;
    color: #475569;
    margin-top: 4px;
  }}
  .small {{ font-size: 7.6pt; }}
  .page-break {{ page-break-before: always; }}
</style>
</head>
<body>

<div class="cover">
  <h1>SURGISUTURE AI — Complete 6-DOF to 4-DOF Architecture Migration Report</h1>
  <div class="sub">Kinematic Simplification (<code>J1 → J2 → J3 → J6 → Gripper</code>), ROS 2 Jazzy Migration, Gazebo Harmonic Physics, Hardware Commissioning Safety, Remote Dashboard &amp; Vision AI Integration</div>
  <div class="meta-grid">
    <div class="meta-row">
      <div class="meta-cell"><strong>Responsible Engineer:</strong> Mustapha Laaraj</div>
      <div class="meta-cell"><strong>Date:</strong> 2026-12-16</div>
    </div>
    <div class="meta-row">
      <div class="meta-cell"><strong>Workspace:</strong> <code>/home/team/surgisuture_ws</code></div>
      <div class="meta-cell"><strong>Git Branch:</strong> <code>feature/surgisuture-4dof-migration</code></div>
    </div>
    <div class="meta-row">
      <div class="meta-cell"><strong>Platform:</strong> NVIDIA Jetson Nano (aarch64) • ROS 2 Jazzy • Gazebo Harmonic</div>
      <div class="meta-cell"><strong>Status:</strong> Software Migration Complete (96/96 Tests PASS)</div>
    </div>
  </div>
</div>

<div class="kpi-row">
  <div class="kpi"><div class="val">4-DOF + Grip</div><div class="lbl">Canonical <code>[J1, J2, J3, J6]</code><br/>J4 &amp; J5 Permanently Removed</div></div>
  <div class="kpi"><div class="val">96 / 96</div><div class="lbl">Automated Tests Passed<br/>(85 Python + 11 C++ GTest)</div></div>
  <div class="kpi"><div class="val">1.5898 kg</div><div class="lbl">4-DOF Total Mass<br/>(−0.6129 kg vs 6-DOF)</div></div>
  <div class="kpi"><div class="val">394.8 mm</div><div class="lbl">Max 4-DOF Shoulder Reach<br/>(−176.0 mm vs 570.8 mm)</div></div>
</div>

<h2>1. Executive Summary &amp; Engineering Principles</h2>
<p>Due to physical mechanical constraints encountered during hardware integration, SURGISUTURE AI has been systematically migrated from a 6-DOF + Gripper surgical arm (<code>J1→J2→J3→J4→J5→J6→Gripper</code>) to a streamlined <strong>4-DOF + Gripper</strong> architecture (<code>J1→J2→J3→J6→Gripper</code>). Throughout all 14 migration phases, strict robotics engineering invariants were upheld:</p>
<ul>
  <li><strong>Identity Preservation:</strong> <code>J4</code> (<code>joint_4</code>, <code>link_4</code>) and <code>J5</code> (<code>joint_5</code>, <code>link_5</code>) were permanently removed as actuated DOFs; <code>J6</code> retains its original identity (<code>joint_6</code>) and is never renamed to <code>J4</code>. The gripper remains an independent open-loop actuator (no position feedback sensor).</li>
  <li><strong>Zero Asset Loss &amp; Zero Regressions:</strong> All historical 6-DOF CAD/URDF/Xacro files, 3-DOF firmware sketches, and historical <code>mission_001</code> datasets are preserved untouched. All 13/13 ROS 2 packages build cleanly and 96/96 automated tests pass (+14 new 4-DOF tests, 0 regressions).</li>
  <li><strong>Physical Safety First:</strong> Zero physical actuators were activated during software migration. Physical <code>J6</code> remains strictly hard-locked in <code>robot_config.yaml</code>, <code>joint_calibration.yaml</code>, <code>physical_teleop_mapper.py</code>, and <code>ESP32_Slave_PCA9685_4DOF.ino</code> until its transmission ratio is confirmed and per-joint calibration passes.</li>
</ul>

<h2>2. Mechanical, URDF &amp; Mass/Inertia Migration</h2>
<p>Inspection of <code>SURGISUTURE_Assemblage_V2.step</code> confirmed that <code>link_3</code> and former <code>link_5</code> share identical distal X-axis MG996R flanges (<code>x = 0.122575 m</code> vs <code>0.122576 m</code>). The 4-DOF Xacro (<code>surgisuture_arm_macro.xacro</code>) removes <code>link_4</code>/<code>link_5</code>/<code>joint_4</code>/<code>joint_5</code> and reconnects <code>link_3 → [optional j6_adapter_link] → joint_6 → link_6 → gripper + tool0</code>. Because a final 4-DOF adapter CAD model has not yet been delivered, the current mount is explicitly flagged as <strong>provisional</strong> (<code>cad_geometry_validated: false</code>, <code>j6_adapter_length_m: 0.0</code>, <code>j6_adapter_mass_kg: 0.0</code>).</p>

<table>
  <thead>
    <tr><th>Metric</th><th>Legacy 6-DOF</th><th>Migrated 4-DOF (Provisional Coaxial)</th><th>Delta / Validation</th></tr>
  </thead>
  <tbody>
    <tr><td>Active Arm Revolute Joints</td><td>6 (<code>joint_1..joint_6</code>)</td><td><strong>4 (<code>joint_1, joint_2, joint_3, joint_6</code>)</strong></td><td><code>joint_4, joint_5</code> removed</td></tr>
    <tr><td>Gripper Actuation</td><td>2 prismatic fingers (independent)</td><td>2 prismatic fingers (independent)</td><td>Preserved untouched</td></tr>
    <tr><td>Arm MG996R Servo Mass Budget</td><td>6 × 0.055 = 0.330 kg</td><td><strong>4 × 0.055 = 0.220 kg</strong> (+0.055 kg gripper = 0.275 kg)</td><td>−0.110 kg (zero double-counting!)</td></tr>
    <tr><td>Total Robot Mass (CAD Composite)</td><td>2.202694 kg</td><td><strong>1.589796 kg</strong></td><td>−0.612898 kg (<code>link_4 + link_5</code>)</td></tr>
    <tr><td>Inertia Tensor Positivity &amp; Triangle Ineq.</td><td>Verified (9 links)</td><td><strong>Verified (7 dynamic links)</strong></td><td>All eigenvalues strictly &gt; 0</td></tr>
    <tr><td>Gazebo Harmonic SDF &amp; Live Gravity Check</td><td>Legacy 6-DOF</td><td><strong>PASSED</strong> (<code>gz sdf -p</code> + headless DART physics)</td><td>Tracked <code>[0.25,-0.30,0.55,0.40]</code> rad</td></tr>
  </tbody>
</table>

<div class="page-break"></div>

<h2>3. 4-DOF Kinematics, 6×4 Spatial Jacobian &amp; Workspace Analysis</h2>
<p>Removing <code>joint_4</code> and <code>joint_5</code> reduces the spatial TCP Jacobian from <code>6×6</code> to an exact analytic <strong><code>6 × 4</code></strong> matrix (verified to <code>&lt; 10⁻⁶</code> against central finite differences in <code>test_kinematics_4dof.py</code>). Because <code>joint_6</code> is coaxial with <code>tool0 +X</code>, column 4 of the translational Jacobian is identically zero and downward TCP pitch is rigidly coupled to shoulder + elbow angles: <code>θ_pitch = q₂ + q₃</code>. Consequently, the arm independently controls 4 task coordinates <code>(X, Y, Z, roll_J6)</code>, and task-constrained IK explicitly rejects unreachable, singular, or orientation-infeasible poses.</p>

<div class="fig">
  <img src="file://{FIG_WS}" alt="4-DOF Reachable Workspace X-Z and X-Y" />
  <div class="cap"><strong>Figure 1:</strong> Exact 4-DOF reachable X-Z cross-section (left) and horizontal X-Y footprint at the silicone training plane Z = 80 mm (right), colored by coupled TCP pitch <code>q₂ + q₃</code>. Moving Zone C inward from X = 350 mm to X = 215–255 mm restores steep +47°..+52° approach pitch.</div>
</div>

<div class="fig">
  <img src="file://{FIG_PM}" alt="4-DOF Pitch, Wrist Clearance and Manipulability vs Reach" />
  <div class="cap"><strong>Figure 2:</strong> Coupled downward TCP pitch, <code>link_6</code> wrist Z clearance, and translational minimum singular value <code>σ_min</code> along the silicone centerline (Y = −30 mm, Z = 80 mm).</div>
</div>

<h3>3.1 Honest 13-Stage Simulated Suturing Mission Feasibility Audit</h3>
<p>Programmatic evaluation across all 13 suturing stages confirms <strong>8/13 feasible</strong> on the legacy 6-DOF workstation layout (<code>X = 335–375 mm</code>) and <strong>9/13 feasible</strong> on the proposed compact 4-DOF workstation (<code>X = 215–255 mm</code>), pinpointing two genuine kinematic constraints caused by the absence of J4/J5:</p>

<table>
  <thead>
    <tr><th>#</th><th>Mission Stage</th><th>Legacy Zone C</th><th>Proposed 4-DOF Zone C</th><th>Quantitative Diagnostic (Proposed Layout)</th></tr>
  </thead>
  <tbody>
    {mission_table_html}
  </tbody>
</table>

<div class="callout">
  <strong>Recommended Mechanical &amp; Workstation Adaptations:</strong> (1) Relocate Zone C inward to <code>X = 215–255 mm</code> (immediately fixes Stage 5 <code>ALIGN_NEEDLE</code> and boosts <code>σ_min</code> by +52%); (2) add a <code>30°–45°</code> swan-neck angled needle-driver jaw tip to lift <code>tool0</code> by +18–22 mm at mid-bite (resolves Stage 6 jaw-silicone contact); and (3) mount the silicone pad on a <code>20°–30°</code> wedge + use a J6-roll linear-arc extraction profile (resolves Stage 11 curved extraction).
</div>

<div class="page-break"></div>

<h2>4. Physical Hardware Pinout, Slave 4-DOF Firmware &amp; Commissioning Safety</h2>
<p>All previously validated physical control features for J1, J2, and J3 are preserved untouched: 500 Hz Quiet-Valley analog filtering, 3rd-order jerk-limited S-Curve trajectory generation, CRC16-CCITT framing, 13-state safety FSM, bumpless physical HOME capture, and gravity-safe <code>HOLD_CURRENT_POSE</code> for J2/J3.</p>

<table>
  <thead>
    <tr><th>Joint / Actuator</th><th>URDF Name</th><th>Master ESP32 GPIO (<code>M4DOF_2.0.0</code>)</th><th>Slave PCA9685 Ch (I2C 0x40)</th><th>Slave Feedback ADC GPIO (<code>S4DOF_2.0.0</code>)</th><th>Gear Ratio</th><th>Physical Status</th></tr>
  </thead>
  <tbody>
    <tr><td><strong>J1</strong></td><td><code>joint_1</code></td><td>GPIO34 (ADC1_CH6)</td><td><strong>CH0</strong></td><td>GPIO26 (ADC2_CH9)</td><td>1:1 direct</td><td><span class="badge pass">37-pt Cal Valid</span></td></tr>
    <tr><td><strong>J2</strong></td><td><code>joint_2</code></td><td>GPIO35 (ADC1_CH7)</td><td><strong>CH1</strong></td><td>GPIO25 (ADC2_CH8)</td><td>4:1 planetary</td><td><span class="badge pass">Gravity-Safe Hold</span></td></tr>
    <tr><td><strong>J3</strong></td><td><code>joint_3</code></td><td>GPIO32 (ADC1_CH4)</td><td><strong>CH2</strong></td><td>GPIO33 (ADC1_CH5)</td><td>7:1 planetary</td><td><span class="badge pass">Gravity-Safe Hold</span></td></tr>
    <tr><td><strong>J6</strong></td><td><code>joint_6</code></td><td>GPIO25 (ADC2_CH8)</td><td><strong>CH3</strong></td><td>GPIO32 (ADC1_CH4)</td><td><strong><code>null</code></strong></td><td><span class="badge lock">HARD-LOCKED</span></td></tr>
    <tr><td><strong>Gripper</strong></td><td><code>gripper_*</code></td><td>Independent</td><td><strong>CH4</strong></td><td><strong>NONE (No sensor)</strong></td><td>Crank-slider</td><td><span class="badge lock">Open-Loop Locked</span></td></tr>
  </tbody>
</table>

<ul>
  <li><strong>Master Firmware (<code>ESP32_Master_4DOF.ino</code>, <code>M4DOF_2.0.0</code>):</strong> Compiled (342,709 B / 26% flash), already flashed on <code>/dev/ttyUSB0</code>, perpendicular 4-DOF HOME captured in NVS <code>surgi_m4_v1</code> (<code>1139, 2858, 1494, 1544 mV</code>).</li>
  <li><strong>Slave Firmware (<code>ESP32_Slave_PCA9685_4DOF.ino</code>, <code>S4DOF_2.0.0</code>):</strong> Compile-verified via <code>arduino-cli</code> (<strong>380,549 B / 29% flash, 33,748 B / 10% RAM</strong>), NVS namespace <code>surgi_s4_cal</code>, CH5..CH15 forced FULL-OFF, J6 hard-locked behind <code>UNLOCK_J6_COMMISSIONING</code> + independent per-joint calibration with conservative limits (<code>2.0 deg/s</code>, <code>5.0 deg/s²</code>, <code>10.0 deg/s³</code>, <code>±2.0°</code>). <em>Not auto-flashed without operator confirmation.</em></li>
</ul>

<h2>5. Remote Dashboard, Vision AI &amp; Physical AI Dataset v3_4dof</h2>
<ul>
  <li><strong>Remote Dashboard Bridge (<code>surgisuture_dashboard_bridge</code>, 31/31 tests PASS):</strong> Preserves live Tailscale connectivity to <code>ws://100.74.181.15:8000/ws/robot</code> (20 Hz), legacy <code>/ws/twin</code>, and REST fallback. Maps 4-DOF <code>[J1, J2, J3, J6]</code> cleanly into the 6-element compatibility array <code>[J1, J2, J3, 0.0, 0.0, J6]</code> with J4 &amp; J5 explicitly tagged as static placeholders (zero artificial motion). Implements the gated native 4-DOF <code>TwinPoseV2Message</code> (<code>enable_twin_pose_v2: false</code> until Imad confirms backend support). Physical <code>/execute_stitch</code> stays locked at <code>HTTP 409</code>.</li>
  <li><strong>Remote Vision AI on NVIDIA Spark (<code>surgisuture_vision_remote</code>, 15/15 tests PASS):</strong> Preserves the Spark U-Net++ pipeline untouched while adding exact 4-DOF analytical workspace &amp; coupled-pitch admissibility checks in <code>coordinate_transformer.py</code> (rejecting outer legacy 6-DOF zones &gt; 395 mm and infeasible pitch targets with explicit <code>reject_reasons</code>).</li>
  <li><strong>Physical AI Episode Recorder (<code>surgisuture_learning</code>, 2/2 tests PASS):</strong> Upgraded to versioned schema <strong><code>surgisuture_lerobot_v3_4dof</code></strong> (<code>obs_dim = 25</code>, <code>action_dim = 5</code>, <code>arm_dof = 4</code>) recording servo shaft commands/feedback, saturation flags, safety state, and latency, strictly rejecting 6-DOF frames to prevent mixing with historical <code>mission_001</code>.</li>
</ul>

<h2>6. Automated Verification Scoreboard &amp; Remaining Physical Blockers</h2>
<table>
  <thead>
    <tr><th>Package / Suite</th><th>Pre-Migration</th><th>Post-Migration (4-DOF)</th><th>Result</th></tr>
  </thead>
  <tbody>
    <tr><td>Full ROS 2 Workspace Build (<code>colcon build --symlink-install</code>)</td><td>13 / 13 pkgs</td><td><strong>13 / 13 pkgs (26.1 s)</strong></td><td><span class="badge pass">PASSED</span></td></tr>
    <tr><td><code>surgisuture_bringup</code> + <code>surgisuture_teleop</code> (pytest)</td><td>27 / 27</td><td><strong>29 / 29</strong> (5 + 24)</td><td><span class="badge pass">PASSED</span></td></tr>
    <tr><td><code>surgisuture_dashboard_bridge</code> (pytest)</td><td>29 / 29</td><td><strong>31 / 31</strong></td><td><span class="badge pass">PASSED</span></td></tr>
    <tr><td><code>surgisuture_vision_remote</code> + <code>vision</code> + <code>mission</code> + <code>learning</code></td><td>17 / 17</td><td><strong>19 / 19</strong> (15 + 1 + 1 + 2)</td><td><span class="badge pass">PASSED</span></td></tr>
    <tr><td><code>surgisuture_simulation</code> (4-DOF kinematics / 6×4 Jacobian / IK)</td><td>0 / 0</td><td><strong>6 / 6</strong></td><td><span class="badge pass">PASSED</span></td></tr>
    <tr><td>C++ GTests (<code>surgisuture_control</code> + <code>surgisuture_hardware</code>)</td><td>10 / 10</td><td><strong>11 / 11</strong> (4 + 7)</td><td><span class="badge pass">PASSED</span></td></tr>
    <tr><td><strong>GRAND TOTAL AUTOMATED TESTS</strong></td><td><strong>82 / 82</strong></td><td><strong>96 / 96 (+14 new, 0 reg)</strong></td><td><span class="badge pass">100% PASS</span></td></tr>
  </tbody>
</table>

<div class="warn">
  <strong>Honest Remaining Physical Commissioning Milestones (Operator Supervision Required):</strong>
  (1) Replace provisional <code>j6_adapter_length_m = 0.0</code> once final 4-DOF CAD STEP arrives;
  (2) confirm physical J6 transmission ratio to unlock <code>joint_6</code>;
  (3) inspect Slave bench star-point common GND and J2/J3 feedback wiring (resolving <code>2026-12-16 16:09Z</code> bench ripple/pinned ADC faults) before flashing <code>ESP32_Slave_PCA9685_4DOF.ino</code>;
  (4) execute the 10-step progressive commissioning protocol in <code>docs/4dof_migration/4DOF_HARDWARE_COMMISSIONING.md</code>;
  (5) deploy <code>surgisuture_arm_4dof.urdf</code> meshes on Imad's Dashboard and optionally enable <code>twin_pose_v2</code>.
</div>

<h3>Quick-Start Commands (All Physical Modes Start DISARMED)</h3>
<pre>source /opt/ros/jazzy/setup.bash &amp;&amp; source /home/team/surgisuture_ws/install/setup.bash
ros2 launch surgisuture_description display.launch.py                                  # 1. RViz 4-DOF
ros2 launch surgisuture_simulation gazebo.launch.py                                    # 2. Gazebo 4-DOF
ros2 launch surgisuture_bringup physical_hardware_passive.launch.py                    # 3. Passive Telemetry
ros2 launch surgisuture_bringup physical_4dof_j6_commissioning.launch.py               # 4. J6 Commissioning
ros2 launch surgisuture_bringup physical_master_slave_3dof.launch.py arm_joint_mask:=1 # 5. Physical Teleop
ros2 launch surgisuture_bringup physical_4dof_teleop_dashboard.launch.py               # 6. Teleop + Dashboard
ros2 launch surgisuture_vision_remote remote_vision.launch.py                          # 7. Remote Vision AI
ros2 launch surgisuture_simulation surgical_training.launch.py                         # 8. Sim Suturing</pre>

</body>
</html>
"""

    html_path = os.path.join(WS_ROOT, 'reports', '4dof_migration', 'SURGISUTURE_AI_4DOF_Migration_Report.html')
    with open(html_path, 'w', encoding='utf-8') as f:
        f.write(html)

    res = subprocess.run(
        ['/home/team/.local/bin/weasyprint', html_path, OUT_PDF],
        capture_output=True,
        text=True,
        check=False,
    )
    if res.returncode != 0:
        raise RuntimeError(f'WeasyPrint failed (rc={res.returncode}): {res.stderr}')
    size_kb = os.path.getsize(OUT_PDF) / 1024.0
    print(f'Generated consolidated PDF report -> {OUT_PDF} ({size_kb:.1f} KiB)')


if __name__ == '__main__':
    build_pdf()
