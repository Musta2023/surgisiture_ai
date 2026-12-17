#!/usr/bin/env python3
"""Built-in ROS 2 JointState publisher + interactive Tkinter slider GUI for SURGISUTURE AI (4-DOF + Gripper).

Works out-of-the-box on Jetson Nano without requiring ros-jazzy-joint-state-publisher-gui.
Publishes /joint_states at 30 Hz strictly for canonical 4-DOF arm joints (J1, J2, J3, J6)
and both symmetric gripper jaws (J4 and J5 permanently removed).
"""

import math
import os
import threading
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# (name, label, min_val, max_val, cad_val, unit, scale_display)
# Canonical 4-DOF arm ordering: [joint_1, joint_2, joint_3, joint_6] + Gripper (J4 & J5 removed)
JOINT_SPECS: List[Tuple[str, str, float, float, float, str, float]] = [
    ('joint_1', 'J1 — Base Yaw (1:1)', -1.570796, 1.570796, 0.0, 'deg', 180.0 / math.pi),
    ('joint_2', 'J2 — Shoulder Pitch (4:1)', -1.570796, 1.570796, -0.400560, 'deg', 180.0 / math.pi),
    ('joint_3', 'J3 — Elbow Pitch (7:1)', -1.570796, 2.094395, 0.850786, 'deg', 180.0 / math.pi),
    ('joint_6', 'J6 — End-Effector Roll', -1.570796, 1.570796, 0.0, 'deg', 180.0 / math.pi),
    ('gripper_left_finger_joint', 'Gripper (ouverture totale)', 0.0, 0.006, 0.002527, 'mm', 2000.0),
]


class SurgisutureJointStatePublisher(Node):
    """Publishes /joint_states at 30 Hz with synchronized parallel gripper jaws."""

    def __init__(self) -> None:
        super().__init__('surgisuture_joint_state_publisher')
        self.declare_parameter('initial_pose', 'cad')
        self.declare_parameter('use_gui', True)
        self.declare_parameter('publish_rate_hz', 30.0)

        self.initial_pose = str(self.get_parameter('initial_pose').value).lower()
        self.use_gui = bool(self.get_parameter('use_gui').value)
        rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))

        self._lock = threading.Lock()
        self._positions: Dict[str, float] = {}
        self.set_preset(self.initial_pose)

        self._pub = self.create_publisher(JointState, '/joint_states', 10)
        self._timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(
            f'Publishing /joint_states at {rate_hz:.0f} Hz (initial_pose={self.initial_pose})'
        )

    def set_preset(self, preset: str) -> None:
        with self._lock:
            for name, _, _, _, cad_val, _, _ in JOINT_SPECS:
                self._positions[name] = cad_val if preset == 'cad' else 0.0

    def set_joint(self, name: str, value: float) -> None:
        with self._lock:
            self._positions[name] = float(value)

    def get_positions(self) -> Dict[str, float]:
        with self._lock:
            return dict(self._positions)

    def _on_timer(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        with self._lock:
            names = [spec[0] for spec in JOINT_SPECS] + ['gripper_right_finger_joint']
            pos = [self._positions[spec[0]] for spec in JOINT_SPECS]
            # Mirror right gripper jaw cleanly
            pos.append(self._positions['gripper_left_finger_joint'])
        msg.name = names
        msg.position = pos
        self._pub.publish(msg)


def run_gui(node: SurgisutureJointStatePublisher) -> None:
    import tkinter as tk

    root = tk.Tk()
    root.title('SURGISUTURE AI — Joint Sliders (4-DOF: J1, J2, J3, J6 + Gripper)')
    root.configure(bg='#1e222a')
    root.resizable(False, False)

    header = tk.Label(
        root,
        text='SURGISUTURE AI 4-DOF — Contrôle J1, J2, J3, J6 + Gripper',
        bg='#1e222a',
        fg='#e5e9f0',
        font=('Sans', 11, 'bold'),
        pady=8,
    )
    header.pack(fill='x', padx=12)

    sliders: Dict[str, Tuple[tk.DoubleVar, tk.Label, str, float]] = {}
    frame = tk.Frame(root, bg='#1e222a')
    frame.pack(padx=12, pady=4)

    init_pos = node.get_positions()

    for row, (name, label, lo, hi, _, unit, disp_scale) in enumerate(JOINT_SPECS):
        tk.Label(
            frame, text=label, bg='#1e222a', fg='#d8dee9', anchor='w', width=26, font=('Sans', 9)
        ).grid(row=row, column=0, sticky='w', pady=3)

        var = tk.DoubleVar(value=init_pos[name])
        val_lbl = tk.Label(
            frame,
            text=f'{init_pos[name] * disp_scale:6.1f} {unit}',
            bg='#1e222a',
            fg='#88c0d0',
            width=11,
            font=('Monospace', 9),
        )
        val_lbl.grid(row=row, column=2, sticky='e', padx=(6, 0))

        def make_cb(jname=name, v=var, lbl=val_lbl, u=unit, sc=disp_scale):
            def _cb(_event=None):
                val = v.get()
                node.set_joint(jname, val)
                lbl.config(text=f'{val * sc:6.1f} {u}')
            return _cb

        res = 0.0001 if unit == 'mm' else 0.005
        scale = tk.Scale(
            frame,
            from_=lo,
            to=hi,
            resolution=res,
            orient='horizontal',
            variable=var,
            showvalue=False,
            length=230,
            bg='#2e3440',
            fg='#eceff4',
            troughcolor='#3b4252',
            highlightthickness=0,
            command=make_cb(),
        )
        scale.grid(row=row, column=1, padx=6)
        sliders[name] = (var, val_lbl, unit, disp_scale)

    def sync_sliders():
        pos = node.get_positions()
        for jname, (var, lbl, unit, sc) in sliders.items():
            val = pos[jname]
            var.set(val)
            lbl.config(text=f'{val * sc:6.1f} {unit}')

    btn_frame = tk.Frame(root, bg='#1e222a')
    btn_frame.pack(fill='x', padx=12, pady=(8, 12))

    def apply_preset(preset: str):
        node.set_preset(preset)
        sync_sliders()

    def set_gripper(val_m: float):
        node.set_joint('gripper_left_finger_joint', val_m)
        sync_sliders()

    btn_style = dict(
        bg='#3b4252', fg='#eceff4', activebackground='#4c566a',
        activeforeground='#ffffff', relief='flat', padx=8, pady=5, font=('Sans', 9)
    )
    tk.Button(btn_frame, text='Pose CAO', command=lambda: apply_preset('cad'), **btn_style).pack(
        side='left', expand=True, fill='x', padx=3
    )
    tk.Button(btn_frame, text='Pose Zéro (L)', command=lambda: apply_preset('zero'), **btn_style).pack(
        side='left', expand=True, fill='x', padx=3
    )
    tk.Button(btn_frame, text='Ouvrir Pince', command=lambda: set_gripper(0.006), **btn_style).pack(
        side='left', expand=True, fill='x', padx=3
    )
    tk.Button(btn_frame, text='Fermer Pince', command=lambda: set_gripper(0.0), **btn_style).pack(
        side='left', expand=True, fill='x', padx=3
    )

    def poll_ros():
        if not rclpy.ok():
            root.quit()
            return
        root.after(100, poll_ros)

    root.after(100, poll_ros)
    root.mainloop()


def main() -> None:
    rclpy.init()
    node = SurgisutureJointStatePublisher()

    has_display = bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
    if node.use_gui and has_display:
        spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin_thread.start()
        try:
            run_gui(node)
        except Exception as exc:
            node.get_logger().warn(f'GUI unavailable ({exc}); continuing headless /joint_states.')
            spin_thread.join()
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
