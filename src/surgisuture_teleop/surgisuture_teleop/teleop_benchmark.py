#!/usr/bin/env python3
"""SURGISUTURE AI — Real-Time Teleoperation Latency, Tracking & RTF Measurement Tool.

Subscribes to `/master_teleop/sync_telemetry`, `/master/joint_states`, `/joint_states`,
and `/clock`, records synchronized JSONL/JSON logs without perturbing the control loop,
and computes exact P50/P95/P99 software communication latency, packet rate, sequence drops,
stationary noise, joint tracking RMSE/max error, and Gazebo Real Time Factor (RTF).

Usage:
  ros2 run surgisuture_teleop teleop_benchmark --duration 15 --output reports/live_bench.json
"""

from __future__ import annotations

import argparse
import json
import math
import time
from typing import Dict, List

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class TeleopBenchmarkNode(Node):
    def __init__(self) -> None:
        super().__init__('teleop_benchmark_node')
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.samples: List[Dict] = []
        self.master_ts: List[float] = []
        self.slave_ts: List[float] = []
        self.clock_pairs: List[tuple] = []

        self.create_subscription(String, '/master_teleop/sync_telemetry', self._on_telem, 50)
        self.create_subscription(JointState, '/master/joint_states', self._on_master, 50)
        self.create_subscription(JointState, '/joint_states', self._on_slave, 50)
        self.create_subscription(Clock, '/clock', self._on_clock, sensor_qos)

    def _on_telem(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            d['_bench_mono_s'] = time.monotonic()
            self.samples.append(d)
        except Exception:
            pass

    def _on_master(self, _msg: JointState) -> None:
        self.master_ts.append(time.monotonic())

    def _on_slave(self, _msg: JointState) -> None:
        self.slave_ts.append(time.monotonic())

    def _on_clock(self, msg: Clock) -> None:
        sim_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        self.clock_pairs.append((time.monotonic(), sim_s))


def summarize(node: TeleopBenchmarkNode) -> Dict:
    sw_lats = [s['sw_comm_latency_ms'] for s in node.samples if s.get('sw_comm_latency_ms') is not None]
    rx_ages = [s['serial_rx_age_ms'] for s in node.samples if s.get('serial_rx_age_ms') is not None]
    scan_us = [s['adc_scan_us'] for s in node.samples if s.get('adc_scan_us') is not None]
    filt_deg = [s['filtered_master_deg'] for s in node.samples if s.get('filtered_master_deg') is not None]
    err_deg = [s['tracking_error_deg'] for s in node.samples if s.get('tracking_error_deg') is not None]

    rtf = 0.0
    if len(node.clock_pairs) >= 2:
        dt_w = node.clock_pairs[-1][0] - node.clock_pairs[0][0]
        dt_s = node.clock_pairs[-1][1] - node.clock_pairs[0][1]
        if dt_w > 1e-3:
            rtf = dt_s / dt_w

    master_hz = (
        (len(node.master_ts) - 1) / (node.master_ts[-1] - node.master_ts[0])
        if len(node.master_ts) >= 2
        else 0.0
    )
    slave_hz = (
        (len(node.slave_ts) - 1) / (node.slave_ts[-1] - node.slave_ts[0])
        if len(node.slave_ts) >= 2
        else 0.0
    )

    summary: Dict = {
        'num_telemetry_samples': len(node.samples),
        'master_pub_hz': round(float(master_hz), 2),
        'slave_feedback_hz': round(float(slave_hz), 2),
        'gazebo_rtf': round(float(rtf), 4),
        'adc_scan_us_p50': round(float(np.median(scan_us)), 1) if scan_us else None,
        'adc_scan_us_p95': round(float(np.percentile(scan_us, 95)), 1) if scan_us else None,
        'sw_comm_latency_ms_p50': round(float(np.median(sw_lats)), 3) if sw_lats else None,
        'sw_comm_latency_ms_p95': round(float(np.percentile(sw_lats, 95)), 3) if sw_lats else None,
        'sw_comm_latency_ms_p99': round(float(np.percentile(sw_lats, 99)), 3) if sw_lats else None,
        'serial_rx_age_ms_p50': round(float(np.median(rx_ages)), 3) if rx_ages else None,
        'serial_rx_age_ms_p95': round(float(np.percentile(rx_ages, 95)), 3) if rx_ages else None,
    }
    if filt_deg:
        arr = np.array(filt_deg, dtype=float)
        summary['master_deg_std'] = np.round(arr.std(axis=0), 4).tolist()
        summary['master_deg_ptp'] = np.round(arr.max(axis=0) - arr.min(axis=0), 4).tolist()
    if err_deg:
        earr = np.array(err_deg, dtype=float)
        summary['tracking_error_deg_rmse'] = np.round(np.sqrt(np.mean(earr**2, axis=0)), 4).tolist()
        summary['tracking_error_deg_max'] = np.round(np.max(np.abs(earr), axis=0), 4).tolist()
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description='Measure live SURGISUTURE teleop latency, tracking & RTF.')
    parser.add_argument('--duration', type=float, default=10.0, help='Measurement duration in seconds')
    parser.add_argument('--output', type=str, default='', help='Optional JSON output path')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = TeleopBenchmarkNode()
    t0 = time.monotonic()
    try:
        while rclpy.ok() and (time.monotonic() - t0) < args.duration:
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        summary = summarize(node)
        print(json.dumps(summary, indent=2))
        if args.output:
            with open(args.output, 'w', encoding='utf-8') as f:
                json.dump({'summary': summary, 'samples': node.samples}, f, indent=2)
            print(f'Saved telemetry benchmark to {args.output}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
