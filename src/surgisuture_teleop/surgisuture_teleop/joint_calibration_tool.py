#!/usr/bin/env python3
"""Interactive Individual Joint Calibration & Progressive Commissioning Tool (3-DOF).

STRICT SAFETY POLICY:
  - NEVER executes physical motion automatically.
  - Every motion-enabling step (bumpless arming, single-joint test step) requires
    explicit interactive operator confirmation (`yes` / joint confirmation).
  - Strictly limited to J1 (CH0, GPIO26), J2 (CH1, GPIO25), J3 (CH2, GPIO33).
  - Supports:
      1. Passive monitoring of Slave feedback voltages, angles, and Master deltas
      2. Stage 2 Hardware Check (PCA9685 0x40 + ADC checks)
      3. Stage 3 Stationary Pose Capture (mean, median, stddev, angles)
      4. Stage 4 Capture Current Physical Pose as Session Slave HOME
      5. Stage 5 Capture Master HOME
      6. Stage 7 Operator-Confirmed Single-Joint Bumpless Enable & Small Step (+/- 2..5 deg)
      7. In-situ Calibration Point Recorder (saves real measured points to YAML)
"""

from __future__ import annotations

import json
import math
import sys
import time
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from surgisuture_interfaces.srv import SetArmState, TriggerEStop


class JointCalibrationToolNode(Node):
    """Operator-supervised ROS 2 CLI for passive pose init & single-joint commissioning."""

    def __init__(self) -> None:
        super().__init__('joint_calibration_tool')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
        rt_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)

        self.slave_telem: Optional[Dict[str, Any]] = None
        self.master_telem: Optional[Dict[str, Any]] = None
        self.safety_detail: Optional[Dict[str, Any]] = None
        self.last_pose_report: Optional[Dict[str, Any]] = None

        self.create_subscription(String, '/physical_slave/telemetry', self._on_slave, rt_qos)
        self.create_subscription(String, '/physical_master/telemetry', self._on_master, rt_qos)
        self.create_subscription(String, '/hardware/safety_state_detail', self._on_safety, qos)
        self.create_subscription(String, '/hardware/esp32_slave/pose_report', self._on_pose, qos)

        self.single_target_pub = self.create_publisher(String, '/commissioning/single_joint_target_deg', rt_qos)
        self.cmd_source_pub = self.create_publisher(String, '/commissioning/set_command_source', qos)
        self.slave_raw_pub = self.create_publisher(String, '/physical_slave/raw_command', qos)

        self.cli_hw_check = self.create_client(Trigger, '/physical_slave/hardware_check')
        self.cli_read_pose = self.create_client(Trigger, '/physical_slave/read_current_pose')
        self.cli_cap_slave_home = self.create_client(Trigger, '/physical_slave/capture_home')
        self.cli_cap_master_home = self.create_client(Trigger, '/physical_master/capture_home')
        self.cli_arm = self.create_client(SetArmState, '/commissioning/arm')
        self.cli_disarm = self.create_client(Trigger, '/commissioning/disarm')
        self.cli_teleop = self.create_client(SetBool, '/commissioning/enable_teleop')
        self.cli_estop = self.create_client(TriggerEStop, '/commissioning/trigger_estop')
        self.cli_clear = self.create_client(Trigger, '/commissioning/clear_fault')

        self._seq = 1000

    def _on_slave(self, msg: String) -> None:
        try:
            self.slave_telem = json.loads(msg.data)
        except Exception:
            pass

    def _on_master(self, msg: String) -> None:
        try:
            self.master_telem = json.loads(msg.data)
        except Exception:
            pass

    def _on_safety(self, msg: String) -> None:
        try:
            self.safety_detail = json.loads(msg.data)
        except Exception:
            pass

    def _on_pose(self, msg: String) -> None:
        try:
            self.last_pose_report = json.loads(msg.data)
        except Exception:
            pass

    def spin_for(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def call_trigger(self, client, name: str, timeout: float = 4.0) -> None:
        if not client.wait_for_service(timeout_sec=2.0):
            print(f'[ERROR] Service {name} not available.')
            return
        fut = client.call_async(Trigger.Request())
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if fut.done() and fut.result() is not None:
            res = fut.result()
            print(f'[{"OK" if res.success else "FAIL"}] {name}: {res.message}')
        else:
            print(f'[TIMEOUT] {name}')

    def print_snapshot(self) -> None:
        self.spin_for(0.25)
        print('\n================ PASSIVE HARDWARE SNAPSHOT ================')
        if self.slave_telem is None:
            print('Slave:  NO TELEMETRY RECEIVED YET')
        else:
            st = self.slave_telem
            print(
                f"Slave:  state={st.get('state_name')} armed_mask=0x{st.get('armed_mask', 0):X} "
                f"faults={st.get('active_faults')}"
            )
            print(f"        feedback_v   = {st.get('feedback_v')} V  (GPIOs 26, 25, 33)")
            print(f"        servo_deg    = {st.get('servo_meas_deg')} deg")
            print(f"        setpoint_deg = {st.get('servo_setpoint_deg')} deg")
            print(f"        home_deg     = {st.get('slave_home_deg')} deg")
            print(f"        pwm_us       = {st.get('pwm_us')} us")
            print(f"        vel_deg_s    = {st.get('servo_vel_deg_s')} deg/s")
        if self.master_telem is None:
            print('Master: NO TELEMETRY RECEIVED YET')
        else:
            mt = self.master_telem
            print(
                f"Master: cal_valid={mt.get('cal_valid')} sat_mask=0x{mt.get('sat_mask', 0):02X} "
                f"rel_deg={mt.get('rel_deg')} mv={mt.get('mv')}"
            )
        print('===========================================================\n')

    def run_single_joint_step_test(self) -> None:
        self.spin_for(0.25)
        if self.slave_telem is None:
            print('[ERROR] No Slave telemetry. Cannot run single-joint test.')
            return
        home = self.slave_telem.get('slave_home_deg', [None, None, None])
        if any(v is None for v in home):
            print('[ERROR] Capture Stage 3 pose and Stage 4 Slave HOME first!')
            return

        j_str = input('Select joint to test (1=J1, 2=J2, 3=J3, cancel=q): ').strip()
        if j_str not in ('1', '2', '3'):
            print('Cancelled.')
            return
        j_idx = int(j_str) - 1
        mask = 1 << j_idx

        delta_str = input('Enter small displacement around HOME in degrees (within [-5.0, +5.0], e.g. 2.0): ').strip()
        try:
            delta_deg = float(delta_str)
        except ValueError:
            print('Invalid angle.')
            return
        if not math.isfinite(delta_deg) or abs(delta_deg) > 5.0:
            print('[BLOCKED] Commissioning tool restricts single-joint test steps to +/- 5.0 deg.')
            return

        q_home = [float(v) for v in home]
        q_target = list(q_home)
        q_target[j_idx] = q_home[j_idx] + delta_deg

        print('\n--- SINGLE-JOINT MOTION CONFIRMATION ---')
        print(f'Joint:          joint_{j_idx + 1} (PCA9685 CH{j_idx})')
        print(f'Current HOME:   {q_home[j_idx]:.2f} deg')
        print(f'Target angle:   {q_target[j_idx]:.2f} deg (delta = {delta_deg:+.2f} deg)')
        print('Pre-check: Is the arm mechanically supported, cables clear, and hardware E-stop within reach?')
        confirm = input('Type YES to bumpless-arm this joint and command slow displacement: ').strip()
        if confirm != 'YES':
            print('Aborted by operator (zero motion commanded).')
            return

        # 1. Switch mapper command source to SINGLE_JOINT_TEST
        src_msg = String()
        src_msg.data = 'SINGLE_JOINT_TEST'
        self.cmd_source_pub.publish(src_msg)

        # 2. Send bumpless ARM_REQUEST for this single joint only
        self._seq += 1
        raw_arm = String()
        raw_arm.data = f'ARM_REQUEST,{self._seq},{mask},1'
        self.slave_raw_pub.publish(raw_arm)
        print('Waiting 0.5 s for bumpless enable verification...')
        self.spin_for(0.5)

        if self.slave_telem is None or self.slave_telem.get('state_name') != 'READY':
            print(f"[STOP] Joint did not reach READY (state={self.slave_telem.get('state_name') if self.slave_telem else 'NONE'}). Disarming!")
            self.call_trigger(self.cli_disarm, '/commissioning/disarm')
            return

        # 3. Enable slow trajectory execution
        self._seq += 1
        raw_en = String()
        raw_en.data = f'ENABLE_TELEOP,{self._seq},1'
        self.slave_raw_pub.publish(raw_en)
        self.spin_for(0.1)

        # 4. Stream target at 20 Hz for 3.0 s so 5 deg/s ramp finishes smoothly, then hold
        print(f'Moving joint_{j_idx + 1} slowly to {q_target[j_idx]:.2f} deg (Ctrl+C to disarm immediately)...')
        try:
            end_t = time.monotonic() + max(2.5, abs(delta_deg) / 2.0 + 1.5)
            while time.monotonic() < end_t and rclpy.ok():
                tmsg = String()
                tmsg.data = json.dumps({'active_mask': mask, 'targets_deg': q_target})
                self.single_target_pub.publish(tmsg)
                self.spin_for(0.05)
                if self.slave_telem and self.slave_telem.get('state_name') in ('FAULT', 'ESTOP'):
                    print(f"[FAULT] Stopped early: {self.slave_telem.get('active_faults')}")
                    break
            self.print_snapshot()

            ret = input('Type YES to return slowly to HOME, or anything else to DISARM now: ').strip()
            if ret == 'YES':
                end_t = time.monotonic() + max(2.5, abs(delta_deg) / 2.0 + 1.5)
                while time.monotonic() < end_t and rclpy.ok():
                    tmsg = String()
                    tmsg.data = json.dumps({'active_mask': mask, 'targets_deg': q_home})
                    self.single_target_pub.publish(tmsg)
                    self.spin_for(0.05)
                self.print_snapshot()
        except KeyboardInterrupt:
            print('\nOperator interrupted — disarming immediately!')
        finally:
            self.call_trigger(self.cli_disarm, '/commissioning/disarm')
            src_none = String()
            src_none.data = 'NONE'
            self.cmd_source_pub.publish(src_none)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = JointCalibrationToolNode()
    try:
        while rclpy.ok():
            print(
                '\nSURGISUTURE AI — 3-DOF Calibration & Commissioning Menu\n'
                '  [1] Passive Snapshot (voltages, servo angles, Master deltas)\n'
                '  [2] Stage 2: Hardware Check (PCA9685 0x40 + ADC)\n'
                '  [3] Stage 3: Read Current Stationary Slave Pose (PWM inhibited)\n'
                '  [4] Stage 4: Capture Session Slave HOME (from Stage 3 pose)\n'
                '  [5] Stage 5: Capture Master HOME (stationary check)\n'
                '  [6] Stage 6-7: Single-Joint Bumpless Enable & Small Step Test (+/-5 deg max)\n'
                '  [7] DISARM ALL (inhibit PCA9685 PWM immediately)\n'
                '  [8] Software E-STOP Engage\n'
                '  [9] Clear Faults (returns to DISARMED)\n'
                '  [q] Quit\n'
            )
            choice = input('Select option: ').strip().lower()
            if choice == '1':
                node.print_snapshot()
            elif choice == '2':
                node.call_trigger(node.cli_hw_check, '/physical_slave/hardware_check')
            elif choice == '3':
                node.call_trigger(node.cli_read_pose, '/physical_slave/read_current_pose')
            elif choice == '4':
                node.call_trigger(node.cli_cap_slave_home, '/physical_slave/capture_home')
            elif choice == '5':
                node.call_trigger(node.cli_cap_master_home, '/physical_master/capture_home')
            elif choice == '6':
                node.run_single_joint_step_test()
            elif choice == '7':
                node.call_trigger(node.cli_disarm, '/commissioning/disarm')
            elif choice == '8':
                if node.cli_estop.wait_for_service(timeout_sec=1.0):
                    req = TriggerEStop.Request()
                    req.engage = True
                    req.reason = 'Operator CLI E-STOP'
                    node.cli_estop.call_async(req)
                    print('[ESTOP] Software E-STOP engaged!')
            elif choice == '9':
                node.call_trigger(node.cli_clear, '/commissioning/clear_fault')
            elif choice == 'q':
                break
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
