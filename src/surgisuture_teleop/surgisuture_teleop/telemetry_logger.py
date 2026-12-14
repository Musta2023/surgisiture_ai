#!/usr/bin/env python3
"""Complete Diagnostic CSV Telemetry Recorder for SURGISUTURE AI Physical 3-DOF Teleoperation.

Records all Section 15 & 19 measurements at 50 Hz while preserving backward-compatible columns:
  - Timestamps, sequence numbers, command age (ms), safety state, fault code, command source
  - Per joint (j1, j2, j3):
      * Master raw ADC, Master voltage (V), calibrated Master relative angle, Master HOME delta
      * Motion scale, gear ratio
      * Requested Slave articulation angle (unclamped & clamped)
      * Unclamped servo target, clamped servo target, S-Curve setpoint, measured servo shaft angle
      * Estimated Slave articulation angle (deg), servo & articulation velocities
      * Shaft tracking error, articulation tracking error, total following error
      * Feedback voltage, PWM pulse width, saturation status & exact saturation reason
"""

from __future__ import annotations

import csv
from datetime import datetime
import json
import math
import os
import time
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


CSV_HEADER: List[str] = [
    'wall_time_s',
    'elapsed_s',
    'slave_seq',
    'master_seq',
    'slave_esp_us',
    'master_esp_us',
    'safety_state',
    'armed_mask',
    'fault_mask',
    'command_source',
    'master_connected',
    'slave_valid_fb',
    'cmd_age_ms',
    'master_sat_mask',
]
for _j in (1, 2, 3):
    CSV_HEADER.extend([
        f'j{_j}_master_raw_adc',
        f'j{_j}_master_v',
        f'j{_j}_master_rel_deg',
        f'j{_j}_motion_scale',
        f'j{_j}_gear_ratio',
        f'j{_j}_slave_home_deg',
        f'j{_j}_slave_joint_home_deg',
        f'j{_j}_req_joint_deg',
        f'j{_j}_unclamped_servo_deg',
        f'j{_j}_requested_deg',
        f'j{_j}_ramped_setpoint_deg',
        f'j{_j}_measured_deg',
        f'j{_j}_measured_joint_deg',
        f'j{_j}_feedback_v',
        f'j{_j}_pwm_us',
        f'j{_j}_vel_deg_s',
        f'j{_j}_joint_vel_deg_s',
        f'j{_j}_tracking_err_deg',
        f'j{_j}_joint_tracking_err_deg',
        f'j{_j}_total_follow_err_deg',
        f'j{_j}_sat_reason',
    ])


def _val_or_empty(arr: Optional[List[Any]], idx: int) -> Any:
    if arr is None or idx >= len(arr) or arr[idx] is None:
        return ''
    return arr[idx]


class PhysicalTelemetryLogger(Node):
    """Records complete live ROS 2 physical 3-DOF diagnostic telemetry to CSV."""

    def __init__(self, **kwargs) -> None:
        super().__init__('physical_telemetry_logger', **kwargs)

        default_dir = os.path.expanduser('~/surgisuture_ws/reports/commissioning_logs')
        self.declare_parameter('output_dir', default_dir)
        self.declare_parameter('session_prefix', 'physical_3dof')

        out_dir = str(self.get_parameter('output_dir').value)
        prefix = str(self.get_parameter('session_prefix').value)
        os.makedirs(out_dir, exist_ok=True)
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        self._csv_path = os.path.join(out_dir, f'{prefix}_{ts}.csv')

        self._fp = open(self._csv_path, 'w', newline='', encoding='utf-8')
        self._writer = csv.writer(self._fp)
        self._writer.writerow(CSV_HEADER)
        self._fp.flush()

        self._t0 = time.monotonic()
        self._row_count = 0
        self._master: Optional[Dict[str, Any]] = None
        self._master_rx_mono = 0.0
        self._diag: Optional[Dict[str, Any]] = None
        self._diag_rx_mono = 0.0
        self._safety: Dict[str, Any] = {}

        rt_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.create_subscription(String, '/physical_master/telemetry', self._on_master, rt_qos)
        self.create_subscription(String, '/physical_slave/telemetry', self._on_slave, rt_qos)
        self.create_subscription(String, '/commissioning/mapping_diagnostics', self._on_diag, rt_qos)
        self.create_subscription(String, '/hardware/safety_state_detail', self._on_safety, qos)

        self.get_logger().info(f'PhysicalTelemetryLogger recording to {self._csv_path}')

    def _on_master(self, msg: String) -> None:
        try:
            self._master = json.loads(msg.data)
            self._master_rx_mono = time.monotonic()
        except Exception:
            pass

    def _on_diag(self, msg: String) -> None:
        try:
            self._diag = json.loads(msg.data)
            self._diag_rx_mono = time.monotonic()
        except Exception:
            pass

    def _on_safety(self, msg: String) -> None:
        try:
            self._safety = json.loads(msg.data)
        except Exception:
            pass

    def _on_slave(self, msg: String) -> None:
        try:
            st = json.loads(msg.data)
        except Exception:
            return

        now_m = time.monotonic()
        master_age_ms = (now_m - self._master_rx_mono) * 1000.0 if self._master_rx_mono > 0.0 else ''
        master_fresh = self._master is not None and (now_m - self._master_rx_mono) < 0.8
        mt = self._master if master_fresh else {}
        dg = self._diag if (self._diag is not None and (now_m - self._diag_rx_mono) < 0.8) else {}

        mv_list = mt.get('mv')
        robot_meas_rad = st.get('robot_meas_rad')
        robot_vel_rad_s = st.get('robot_vel_rad_s')
        ratios = dg.get('gear_ratios', [1.0, 4.0, 7.0])

        row: List[Any] = [
            f'{time.time():.6f}',
            f'{now_m - self._t0:.4f}',
            st.get('seq', 0),
            mt.get('seq', ''),
            st.get('esp_us', 0),
            mt.get('esp_us', ''),
            st.get('state_name', 'UNKNOWN'),
            st.get('armed_mask', 0),
            f"0x{int(st.get('fault_mask', 0)):04X}",
            self._safety.get('command_source', 'NONE'),
            1 if master_fresh else 0,
            1 if st.get('has_valid_feedback', False) else 0,
            f'{master_age_ms:.1f}' if isinstance(master_age_ms, float) else '',
            mt.get('sat_mask', ''),
        ]

        for i in range(3):
            m_v = round(float(mv_list[i]) * 0.001, 4) if (mv_list and i < len(mv_list) and mv_list[i] is not None) else ''
            r_rad = _val_or_empty(robot_meas_rad, i)
            meas_j_deg = round(math.degrees(float(r_rad)), 3) if r_rad != '' else ''
            rv_rad = _val_or_empty(robot_vel_rad_s, i)
            vel_j_deg = round(math.degrees(float(rv_rad)), 3) if rv_rad != '' else ''
            sh_err = _val_or_empty(st.get('tracking_error_deg'), i)
            r_val = float(ratios[i]) if (ratios and i < len(ratios)) else 1.0
            j_err = round(float(sh_err) / r_val, 3) if (sh_err != '' and abs(r_val) > 1e-6) else ''

            row.extend([
                _val_or_empty(mt.get('raw_adc'), i),
                m_v,
                _val_or_empty(mt.get('rel_deg'), i),
                _val_or_empty(dg.get('motion_scales'), i),
                r_val,
                _val_or_empty(st.get('slave_home_deg'), i),
                _val_or_empty(dg.get('slave_joint_home_deg'), i),
                _val_or_empty(dg.get('slave_joint_target_unclamped_deg'), i),
                _val_or_empty(dg.get('servo_target_unclamped_deg'), i),
                _val_or_empty(st.get('servo_requested_deg'), i),
                _val_or_empty(st.get('servo_setpoint_deg'), i),
                _val_or_empty(st.get('servo_meas_deg'), i),
                meas_j_deg,
                _val_or_empty(st.get('feedback_v'), i),
                _val_or_empty(st.get('pwm_us'), i),
                _val_or_empty(st.get('servo_vel_deg_s'), i),
                vel_j_deg,
                sh_err,
                j_err,
                _val_or_empty(st.get('total_following_error_deg'), i),
                _val_or_empty(dg.get('saturation_reasons'), i),
            ])

        self._writer.writerow(row)
        self._row_count += 1
        if (self._row_count % 50) == 0:
            self._fp.flush()

    def destroy_node(self) -> None:
        try:
            self._fp.flush()
            self._fp.close()
            self.get_logger().info(f'Saved {self._row_count} telemetry rows to {self._csv_path}')
        except Exception:
            pass
        super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = PhysicalTelemetryLogger()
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
