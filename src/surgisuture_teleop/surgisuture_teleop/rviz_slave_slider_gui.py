"""Safety-gated RViz2 4-DOF Slider GUI coupled to the real physical Slave safety stack.

STRICT SAFETY & HONESTY INVARIANTS:
  - NEVER opens any serial port or commands PCA9685 directly.
  - Routes all target commands strictly through `/commissioning/single_joint_target_deg`
    -> `physical_teleop_mapper` -> `physical_slave_bridge` -> ESP32 Slave S-Curve + safety FSM.
  - Always publishes REAL measured MG996R analog feedback (`robot_meas_rad`) onto
    `/joint_states` so RViz2 faithfully reproduces actual physical Slave motion.
  - Sliders command relative articulation deltas around the captured physical HOME pose
    (`delta = 0.0 deg` at start -> 100% bumpless, zero startup jump!).
  - Applies gearbox ratios (J1=1:1, J2=4:1, J3=7:1) EXACTLY ONCE when computing servo target.
  - J6 and Gripper remain strictly LOCKED on physical hardware until independently commissioned.
  - Includes immediate PAUSE (gravity-safe hold), DISARM, and SOFTWARE E-STOP buttons.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Any, Dict, List, Optional
import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from surgisuture_interfaces.srv import TriggerEStop

from surgisuture_teleop.serial_protocol import SafetyStateId

CANONICAL_4DOF_JS_NAMES = [
    'joint_1',
    'joint_2',
    'joint_3',
    'joint_6',
    'gripper_left_finger_joint',
    'gripper_right_finger_joint',
]


def _load_slave_gear_config(cal_path: str) -> Dict[str, Any]:
    if not cal_path:
        try:
            cal_path = os.path.join(
                get_package_share_directory('surgisuture_bringup'),
                'config',
                'joint_calibration.yaml',
            )
        except Exception:
            cal_path = '/home/team/surgisuture_ws/src/surgisuture_bringup/config/joint_calibration.yaml'
    with open(cal_path, 'r', encoding='utf-8') as fh:
        data = yaml.safe_load(fh) or {}
    joints = (data.get('slave_servos') or {}).get('joints') or {}
    ratios: List[float] = []
    tdirs: List[float] = []
    mech_min: List[float] = []
    mech_max: List[float] = []
    for jn, def_r in (('joint_1', 1.0), ('joint_2', 4.0), ('joint_3', 7.0)):
        jc = joints.get(jn) or {}
        ratios.append(float(jc.get('transmission_ratio', def_r)))
        tdirs.append(1.0 if float(jc.get('servo_to_joint_sign', 1.0)) >= 0.0 else -1.0)
        mech_min.append(float(jc.get('servo_mech_min_deg', 15.0)))
        mech_max.append(float(jc.get('servo_mech_max_deg', 165.0)))
    return {
        'gear_ratios': ratios,
        'trans_dirs': tdirs,
        'mech_min': mech_min,
        'mech_max': mech_max,
    }


class RvizSlaveSliderNode(Node):
    """Bridges Tkinter sliders -> SINGLE_JOINT_TEST targets and physical Slave feedback -> RViz2."""

    def __init__(self) -> None:
        super().__init__('rviz_slave_slider_gui')
        self.declare_parameter('joint_calibration_file', '')
        self.declare_parameter('allowed_joint_mask', 1)  # Default 1 = J1 ONLY! (1=J1, 2=J2, 4=J3, 7=J1..J3)
        self.declare_parameter('max_slider_delta_deg', [25.0, 12.0, 8.0])
        self.declare_parameter('command_rate_hz', 20.0)
        self.declare_parameter('publish_rviz_joint_states', True)

        cal_path = str(self.get_parameter('joint_calibration_file').value)
        gcfg = _load_slave_gear_config(cal_path)
        self.gear_ratios: List[float] = gcfg['gear_ratios']
        self.trans_dirs: List[float] = gcfg['trans_dirs']
        self.mech_min: List[float] = gcfg['mech_min']
        self.mech_max: List[float] = gcfg['mech_max']

        self.allowed_mask: int = int(self.get_parameter('allowed_joint_mask').value) & 0x07
        raw_lim = list(self.get_parameter('max_slider_delta_deg').value)
        self.max_delta_deg: List[float] = [
            float(raw_lim[i]) if i < len(raw_lim) else 10.0 for i in range(3)
        ]
        self._publish_js: bool = bool(self.get_parameter('publish_rviz_joint_states').value)

        self._lock = threading.Lock()
        self._delta_cmd_deg: List[float] = [0.0, 0.0, 0.0]
        self._slave_telem: Optional[Dict[str, Any]] = None
        self._safety_detail: Optional[Dict[str, Any]] = None
        self._last_valid_robot_rad: List[float] = [0.0, 0.0, 0.0]
        self._home_servo_deg: List[Optional[float]] = [None, None, None]

        # Publishers
        self._sjt_pub = self.create_publisher(String, '/commissioning/single_joint_target_deg', 10)
        self._src_pub = self.create_publisher(String, '/commissioning/set_command_source', 10)
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10) if self._publish_js else None

        # Subscriptions (strictly real physical feedback & safety state)
        self.create_subscription(String, '/physical_slave/telemetry', self._on_slave_telemetry, 10)
        self.create_subscription(String, '/hardware/safety_state_detail', self._on_safety_detail, 10)

        # Safety service clients
        self._cli_teleop = self.create_client(SetBool, '/commissioning/enable_teleop')
        self._cli_disarm = self.create_client(Trigger, '/commissioning/disarm')
        self._cli_estop = self.create_client(TriggerEStop, '/commissioning/trigger_estop')

        rate_hz = max(5.0, float(self.get_parameter('command_rate_hz').value))
        self.create_timer(1.0 / rate_hz, self._on_tick)
        self.get_logger().info(
            f'RvizSlaveSliderNode started | allowed_mask=0x{self.allowed_mask:X} | '
            f'gear_ratios={self.gear_ratios} | max_delta_deg={self.max_delta_deg}'
        )

    def _on_slave_telemetry(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            self._slave_telem = data
            rr = data.get('robot_meas_rad') or []
            for i in range(min(3, len(rr))):
                val = rr[i]
                if val is not None and math.isfinite(float(val)):
                    self._last_valid_robot_rad[i] = float(val)
            sh = data.get('slave_home_deg') or []
            if len(sh) == 3:
                self._home_servo_deg = [
                    (float(v) if v is not None and math.isfinite(float(v)) else None) for v in sh
                ]

    def _on_safety_detail(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            self._safety_detail = data

    def set_slider_delta_deg(self, joint_idx: int, delta_deg: float) -> None:
        if joint_idx < 0 or joint_idx >= 3:
            return
        lim = abs(self.max_delta_deg[joint_idx])
        clamped = max(-lim, min(lim, float(delta_deg)))
        with self._lock:
            self._delta_cmd_deg[joint_idx] = clamped

    def reset_deltas_to_zero(self) -> None:
        with self._lock:
            self._delta_cmd_deg = [0.0, 0.0, 0.0]

    def request_pause_hold(self) -> None:
        if self._cli_teleop.service_is_ready():
            req = SetBool.Request()
            req.data = False
            self._cli_teleop.call_async(req)

    def request_disarm(self) -> None:
        if self._cli_disarm.service_is_ready():
            self._cli_disarm.call_async(Trigger.Request())

    def request_estop(self) -> None:
        if self._cli_estop.service_is_ready():
            req = TriggerEStop.Request()
            req.engage = True
            req.reason = 'Operator E-STOP button pressed in RViz Slider GUI'
            self._cli_estop.call_async(req)

    def get_ui_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            st = dict(self._slave_telem) if self._slave_telem else {}
            sd = dict(self._safety_detail) if self._safety_detail else {}
            return {
                'state_name': str(st.get('state_name', sd.get('state_name', 'WAITING'))),
                'state_id': int(st.get('state_id', -1)),
                'armed_mask': int(st.get('armed_mask', 0)),
                'active_faults': list(st.get('active_faults', [])),
                'mv': list(st.get('feedback_mv', st.get('mv', [0, 0, 0]))),
                'servo_meas_deg': list(st.get('servo_meas_deg', [None, None, None])),
                'robot_meas_deg': [math.degrees(r) for r in self._last_valid_robot_rad],
                'home_servo_deg': list(self._home_servo_deg),
                'deltas_deg': list(self._delta_cmd_deg),
                'tracking_err': list(st.get('tracking_error_deg', [None, None, None])),
                'cmd_source': str(sd.get('command_source', 'NONE')),
            }

    def _on_tick(self) -> None:
        with self._lock:
            st = self._slave_telem
            meas_rad = list(self._last_valid_robot_rad)
            deltas = list(self._delta_cmd_deg)
            homes = list(self._home_servo_deg)

        # 1. Always publish REAL MEASURED physical Slave articulation pose to RViz2 /joint_states
        #    (J1, J2, J3 = physical measured radians; J6 & Gripper = static 0.0 uncommissioned)
        if self._js_pub is not None:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(CANONICAL_4DOF_JS_NAMES)
            js.position = [meas_rad[0], meas_rad[1], meas_rad[2], 0.0, 0.0, 0.0]
            self._js_pub.publish(js)

        if st is None:
            return

        state_id = int(st.get('state_id', -1))
        armed_mask = int(st.get('armed_mask', 0))
        eff_mask = armed_mask & self.allowed_mask
        has_home = all(h is not None and math.isfinite(h) for h in homes)

        # 2. Stream SINGLE_JOINT_TEST servo targets ONLY when Slave is in TELEOPERATION & armed!
        if state_id != int(SafetyStateId.TELEOPERATION) or eff_mask == 0 or not has_home:
            return

        targets_servo_deg: List[float] = []
        for i in range(3):
            h_i = float(homes[i])  # type: ignore[arg-type]
            if eff_mask & (1 << i):
                # Convert requested articulation delta -> servo shaft target (applied ONCE!)
                raw_s = h_i + self.trans_dirs[i] * self.gear_ratios[i] * deltas[i]
                clamped_s = max(self.mech_min[i], min(self.mech_max[i], raw_s))
                targets_servo_deg.append(round(clamped_s, 3))
            else:
                targets_servo_deg.append(round(h_i, 3))

        msg = String()
        msg.data = json.dumps({
            'active_mask': eff_mask,
            'targets_deg': targets_servo_deg,
        })
        self._sjt_pub.publish(msg)


def run_gui(node: RvizSlaveSliderNode) -> None:
    import tkinter as tk

    root = tk.Tk()
    root.title('SURGISUTURE AI 4-DOF — RViz Sliders ↔ Physical Slave')
    root.configure(bg='#1e222a')
    root.resizable(False, False)

    tk.Label(
        root,
        text='SURGISUTURE AI — Contrôle Supervisé RViz ↔ Bras Slave Réel',
        bg='#1e222a',
        fg='#e5e9f0',
        font=('Sans', 11, 'bold'),
        pady=6,
    ).pack(fill='x', padx=12)

    status_lbl = tk.Label(
        root,
        text='État: en attente télémétrie Slave...',
        bg='#2e3440',
        fg='#ebcb8b',
        font=('Monospace', 9, 'bold'),
        pady=5,
        padx=8,
    )
    status_lbl.pack(fill='x', padx=12, pady=(0, 8))

    frame = tk.Frame(root, bg='#1e222a')
    frame.pack(padx=12, pady=4)

    joint_meta = [
        (0, 'J1 — Base Yaw (1:1)'),
        (1, 'J2 — Shoulder Pitch (4:1)'),
        (2, 'J3 — Elbow Pitch (7:1)'),
    ]

    slider_vars: List[tk.DoubleVar] = []
    slider_widgets: List[tk.Scale] = []
    info_labels: List[tk.Label] = []

    for row, (idx, title) in enumerate(joint_meta):
        allowed = bool(node.allowed_mask & (1 << idx))
        lim = abs(node.max_delta_deg[idx])
        tk.Label(
            frame,
            text=title + ('' if allowed else ' [VERROUILLÉ]'),
            bg='#1e222a',
            fg='#eceff4' if allowed else '#6c7686',
            anchor='w',
            width=30,
            font=('Sans', 9, 'bold' if allowed else 'normal'),
        ).grid(row=row, column=0, sticky='w', pady=4)

        var = tk.DoubleVar(value=0.0)
        slider_vars.append(var)

        def make_cb(j=idx, v=var):
            def _cb(_event=None):
                node.set_slider_delta_deg(j, v.get())
            return _cb

        sc = tk.Scale(
            frame,
            from_=-lim,
            to=lim,
            resolution=0.5,
            orient='horizontal',
            variable=var,
            showvalue=False,
            length=220,
            state='normal' if allowed else 'disabled',
            bg='#2e3440',
            fg='#eceff4',
            troughcolor='#3b4252' if allowed else '#232730',
            highlightthickness=0,
            command=make_cb(),
        )
        sc.grid(row=row, column=1, padx=6)
        slider_widgets.append(sc)

        lbl = tk.Label(
            frame,
            text='Δ= +0.0° | réel=  ---°',
            bg='#1e222a',
            fg='#88c0d0' if allowed else '#6c7686',
            width=26,
            anchor='e',
            font=('Monospace', 9),
        )
        lbl.grid(row=row, column=2, sticky='e', padx=(6, 0))
        info_labels.append(lbl)

    # Read-only indicators for uncommissioned J6 and Gripper
    tk.Label(
        frame,
        text='J6 — End-Effector Roll [VERROUILLÉ — ratio null]',
        bg='#1e222a',
        fg='#6c7686',
        anchor='w',
        font=('Sans', 9),
    ).grid(row=3, column=0, columnspan=3, sticky='w', pady=(6, 2))
    tk.Label(
        frame,
        text='Gripper [VERROUILLÉ — non commissionné]',
        bg='#1e222a',
        fg='#6c7686',
        anchor='w',
        font=('Sans', 9),
    ).grid(row=4, column=0, columnspan=3, sticky='w', pady=(0, 6))

    btn_frame = tk.Frame(root, bg='#1e222a')
    btn_frame.pack(fill='x', padx=12, pady=(6, 12))

    def on_recenter():
        node.reset_deltas_to_zero()
        for v in slider_vars:
            v.set(0.0)

    tk.Button(
        btn_frame, text='Δ = 0° (HOME)', command=on_recenter,
        bg='#3b4252', fg='#eceff4', relief='flat', padx=8, pady=6, font=('Sans', 9, 'bold')
    ).pack(side='left', expand=True, fill='x', padx=3)
    tk.Button(
        btn_frame, text='PAUSE (HOLD)', command=node.request_pause_hold,
        bg='#d08770', fg='#1e222a', relief='flat', padx=8, pady=6, font=('Sans', 9, 'bold')
    ).pack(side='left', expand=True, fill='x', padx=3)
    tk.Button(
        btn_frame, text='DISARM', command=node.request_disarm,
        bg='#bf616a', fg='#ffffff', relief='flat', padx=8, pady=6, font=('Sans', 9, 'bold')
    ).pack(side='left', expand=True, fill='x', padx=3)
    tk.Button(
        btn_frame, text='E-STOP', command=node.request_estop,
        bg='#b30000', fg='#ffffff', relief='flat', padx=10, pady=6, font=('Sans', 9, 'bold')
    ).pack(side='left', expand=True, fill='x', padx=3)

    def poll_ui():
        if not rclpy.ok():
            root.quit()
            return
        snap = node.get_ui_snapshot()
        faults = ','.join(snap['active_faults']) if snap['active_faults'] else 'aucun'
        status_lbl.config(
            text=(
                f"État: {snap['state_name']} | mask=0x{snap['armed_mask']:X} | "
                f"src={snap['cmd_source']} | défauts: {faults}"
            ),
            fg='#a3be8c' if snap['state_name'] == 'TELEOPERATION' else (
                '#bf616a' if snap['active_faults'] else '#ebcb8b'
            ),
        )
        mvs = snap['mv']
        rdeg = snap['robot_meas_deg']
        deltas = snap['deltas_deg']
        for i in range(3):
            v_str = f'{mvs[i] / 1000.0:.2f}V' if i < len(mvs) else '--V'
            info_labels[i].config(
                text=f'Δ={deltas[i]:+5.1f}° | réel={rdeg[i]:+5.1f}° ({v_str})'
            )
        root.after(100, poll_ui)

    root.after(100, poll_ui)
    root.mainloop()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = RvizSlaveSliderNode()
    has_display = bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
    if has_display:
        spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin_thread.start()
        try:
            run_gui(node)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    else:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
