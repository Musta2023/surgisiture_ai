#!/usr/bin/env python3
"""13-State Hardware Safety State Machine & Commissioning Supervisor for SURGISUTURE AI.

States (Section 16):
  BOOT, HARDWARE_CHECK, DISARMED, READ_CURRENT_POSE, CALIBRATION,
  HOME_CAPTURED, WAIT_FOR_ARMING, ARMING, READY, TELEOPERATION,
  PAUSED, FAULT, ESTOP

Strict Safety Invariants:
  - Starts DISARMED (after BOOT -> HARDWARE_CHECK); NEVER auto-arms.
  - NEVER commands automatic HOME movement or automatic fault recovery.
  - Prevents motion unless:
      * PCA9685 detected and healthy
      * Feedback valid on all requested joints
      * Current Slave pose read & session HOME captured
      * Master HOME captured & Master near HOME (for teleop)
      * No active faults or E-stop
      * Explicit operator confirmation received
  - Locks Master HOME recalibration whenever Slave is armed or teleoperating.
  - Enforces explicit command-source selection ("NONE" | "SINGLE_JOINT_TEST" | "PHYSICAL_TELEOP").
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from surgisuture_interfaces.msg import HardwareStatus, SafetyState
from surgisuture_interfaces.srv import SetArmState, TriggerEStop

from surgisuture_teleop.serial_protocol import (
    SPEED_PROFILE_SPECS,
    SafetyStateId,
    SpeedProfileId,
)


@dataclass
class SafetyContext:
    state: SafetyStateId = SafetyStateId.BOOT
    pca_ok: bool = False
    slave_connected: bool = False
    master_connected: bool = False
    slave_feedback_valid: bool = False
    slave_pose_captured: bool = False
    slave_home_captured: bool = False
    master_home_captured: bool = False
    master_max_delta_deg: float = 0.0
    calibration_validated_mask: int = 0
    armed_mask: int = 0
    active_joint_mask: int = 1        # Default single joint J1 for progressive commissioning!
    profile_id: SpeedProfileId = SpeedProfileId.ULTRA_SLOW
    command_source: str = 'NONE'
    software_estop: bool = False
    hardware_estop: bool = False
    active_faults: List[str] = field(default_factory=list)
    last_transition_reason: str = 'Initial boot'


class HardwareSafetyStateMachine:
    """Deterministic, unit-testable 13-state safety FSM (Section 16)."""

    def __init__(
        self,
        arm_max_master_delta_deg: float = 2.0,
        require_validated_cal: bool = False,
    ) -> None:
        self.ctx = SafetyContext()
        self.arm_max_master_delta_deg = arm_max_master_delta_deg
        self.require_validated_cal = require_validated_cal

    def transition_to(self, new_state: SafetyStateId, reason: str) -> None:
        self.ctx.state = new_state
        self.ctx.last_transition_reason = reason

    def complete_boot(self) -> None:
        if self.ctx.state == SafetyStateId.BOOT:
            self.transition_to(SafetyStateId.HARDWARE_CHECK, 'Boot complete -> hardware check')

    def evaluate_hardware_check(
        self,
        slave_connected: bool,
        pca_ok: bool,
        feedback_valid: bool,
        hw_estop: bool = False,
    ) -> Tuple[bool, str]:
        self.ctx.slave_connected = slave_connected
        self.ctx.pca_ok = pca_ok
        self.ctx.slave_feedback_valid = feedback_valid
        self.ctx.hardware_estop = hw_estop
        self.ctx.active_faults.clear()

        if hw_estop or self.ctx.software_estop:
            self.ctx.active_faults.append('ESTOP_ACTIVE')
            self.transition_to(SafetyStateId.ESTOP, 'Hardware or software E-stop active')
            return False, 'E-Stop active'

        if not slave_connected:
            self.ctx.active_faults.append('SLAVE_DISCONNECTED')
        if not pca_ok:
            self.ctx.active_faults.append('PCA9685_UNAVAILABLE')
        if not feedback_valid:
            self.ctx.active_faults.append('SLAVE_FEEDBACK_INVALID')

        if self.ctx.active_faults:
            self.transition_to(SafetyStateId.FAULT, f'Hardware check failed: {self.ctx.active_faults}')
            return False, f'Hardware check failed: {", ".join(self.ctx.active_faults)}'

        self.transition_to(SafetyStateId.DISARMED, 'Hardware check passed (PWM inhibited)')
        return True, 'Hardware check passed; system DISARMED'

    def begin_read_pose(self) -> Tuple[bool, str]:
        if self.ctx.state not in (
            SafetyStateId.DISARMED,
            SafetyStateId.HOME_CAPTURED,
            SafetyStateId.WAIT_FOR_ARMING,
        ):
            return False, f'Cannot read pose from state {self.ctx.state.name}'
        self.transition_to(SafetyStateId.READ_CURRENT_POSE, 'Stage 3 passive pose read started')
        return True, 'Reading stationary Slave pose (PWM inhibited)'

    def complete_read_pose(self, valid: bool) -> Tuple[bool, str]:
        if not valid:
            self.ctx.slave_pose_captured = False
            if 'POSE_UNSTABLE' not in self.ctx.active_faults:
                self.ctx.active_faults.append('POSE_UNSTABLE')
            self.transition_to(SafetyStateId.FAULT, 'Stage 3 pose unstable or invalid ADC')
            return False, 'Pose capture rejected (unstable or invalid ADC)'
        self.ctx.slave_pose_captured = True
        self.transition_to(SafetyStateId.DISARMED, 'Stage 3 passive pose validated')
        return True, 'Passive pose validated'

    def capture_slave_home(self) -> Tuple[bool, str]:
        if not self.ctx.slave_pose_captured:
            return False, 'Stage 3 passive pose must be validated before capturing Slave HOME'
        if self.ctx.state in (SafetyStateId.ESTOP, SafetyStateId.FAULT, SafetyStateId.TELEOPERATION, SafetyStateId.ARMING):
            return False, f'Cannot capture Slave HOME in state {self.ctx.state.name}'
        self.ctx.slave_home_captured = True
        self.transition_to(SafetyStateId.HOME_CAPTURED, 'Stage 4 session Slave HOME captured')
        self.transition_to(SafetyStateId.WAIT_FOR_ARMING, 'Waiting for Master HOME & operator arming')
        return True, 'Session Slave HOME captured -> WAIT_FOR_ARMING'

    def request_arm(self, joint_mask: int, operator_confirmed: bool, require_master: bool = False) -> Tuple[bool, str]:
        if not operator_confirmed:
            return False, 'Arming rejected: operator_confirmed must be true'
        if self.ctx.software_estop or self.ctx.hardware_estop or self.ctx.state == SafetyStateId.ESTOP:
            return False, 'Arming rejected: E-stop active'
        if self.ctx.state == SafetyStateId.FAULT or self.ctx.active_faults:
            return False, f'Arming rejected: active faults {self.ctx.active_faults}'
        if not self.ctx.slave_connected or not self.ctx.pca_ok:
            return False, 'Arming rejected: Slave or PCA9685 not ready'
        if not self.ctx.slave_feedback_valid:
            return False, 'Arming rejected: Slave analog feedback invalid'
        if not self.ctx.slave_home_captured:
            return False, 'Arming rejected: Slave session HOME not captured (run Stage 3 & 4 first)'
        mask = joint_mask & 0x07
        if mask == 0:
            return False, 'Arming rejected: joint_mask must select at least one of J1/J2/J3'
        if self.require_validated_cal and ((self.ctx.calibration_validated_mask & mask) != mask):
            return False, 'Arming rejected: selected joint calibration not marked validated'
        if require_master:
            if not self.ctx.master_connected or not self.ctx.master_home_captured:
                return False, 'Arming rejected: Master not connected or Master HOME not captured'
            if abs(self.ctx.master_max_delta_deg) > self.arm_max_master_delta_deg:
                return False, (
                    f'Arming rejected: Master delta {self.ctx.master_max_delta_deg:.2f} deg '
                    f'> {self.arm_max_master_delta_deg:.2f} deg'
                )

        self.ctx.active_joint_mask = mask
        self.transition_to(SafetyStateId.ARMING, f'Operator authorized bumpless enable mask=0x{mask:X}')
        return True, f'Bumpless arming initiated for joint mask 0x{mask:X}'

    def confirm_armed_ready(self, armed_mask: int) -> None:
        self.ctx.armed_mask = armed_mask & 0x07
        if self.ctx.state == SafetyStateId.ARMING and self.ctx.armed_mask != 0:
            self.transition_to(SafetyStateId.READY, 'Bumpless enable succeeded -> READY')

    def enable_teleoperation(self, enable: bool, command_source: str = 'PHYSICAL_TELEOP') -> Tuple[bool, str]:
        if not enable:
            if self.ctx.state == SafetyStateId.TELEOPERATION:
                self.ctx.command_source = 'NONE'
                self.transition_to(SafetyStateId.PAUSED, 'Operator paused teleoperation')
            return True, 'Motion paused (holding current pose)'

        if self.ctx.state not in (SafetyStateId.READY, SafetyStateId.PAUSED):
            return False, f'Cannot enable motion from state {self.ctx.state.name} (must be READY or PAUSED)'
        if self.ctx.armed_mask == 0 or self.ctx.active_faults:
            return False, 'Cannot enable motion: joints not armed or fault active'
        if command_source == 'PHYSICAL_TELEOP':
            if not self.ctx.master_connected or not self.ctx.master_home_captured:
                return False, 'Cannot start PHYSICAL_TELEOP: Master not ready or HOME not captured'
            if abs(self.ctx.master_max_delta_deg) > self.arm_max_master_delta_deg:
                return False, (
                    f'Cannot start PHYSICAL_TELEOP: Master offset {self.ctx.master_max_delta_deg:.2f} deg '
                    f'> {self.arm_max_master_delta_deg:.2f} deg'
                )
        elif command_source != 'SINGLE_JOINT_TEST':
            return False, f'Invalid physical command_source: {command_source}'

        self.ctx.command_source = command_source
        self.transition_to(SafetyStateId.TELEOPERATION, f'Operator enabled {command_source}')
        return True, f'Active motion enabled ({command_source})'

    def disarm(self, reason: str = 'Operator requested DISARM') -> Tuple[bool, str]:
        self.ctx.armed_mask = 0
        self.ctx.command_source = 'NONE'
        if self.ctx.state != SafetyStateId.ESTOP:
            self.transition_to(SafetyStateId.DISARMED, reason)
        return True, 'Disarmed (PWM inhibited)'

    def trigger_estop(self, engage: bool, reason: str = '') -> Tuple[bool, str]:
        if engage:
            self.ctx.software_estop = True
            self.ctx.armed_mask = 0
            self.ctx.command_source = 'NONE'
            if 'SW_ESTOP' not in self.ctx.active_faults:
                self.ctx.active_faults.append('SW_ESTOP')
            self.transition_to(SafetyStateId.ESTOP, f'E-stop engaged: {reason}')
            return True, f'E-Stop ENGAGED ({reason})'
        if self.ctx.hardware_estop:
            return False, 'Cannot release E-stop while hardware E-stop is still active'
        self.ctx.software_estop = False
        self.ctx.active_faults = [f for f in self.ctx.active_faults if 'ESTOP' not in f]
        self.ctx.armed_mask = 0
        self.ctx.command_source = 'NONE'
        self.transition_to(SafetyStateId.DISARMED, 'E-stop released -> DISARMED (manual re-arm required)')
        return True, 'E-Stop released; system remains DISARMED'

    def raise_fault(self, fault_code: str) -> None:
        if fault_code not in self.ctx.active_faults:
            self.ctx.active_faults.append(fault_code)
        self.ctx.command_source = 'NONE'
        if self.ctx.state != SafetyStateId.ESTOP:
            self.transition_to(SafetyStateId.FAULT, f'Fault raised: {fault_code}')

    def clear_faults(self) -> Tuple[bool, str]:
        if self.ctx.state == SafetyStateId.ESTOP or self.ctx.software_estop or self.ctx.hardware_estop:
            return False, 'Cannot clear faults while E-stop is active'
        self.ctx.active_faults.clear()
        self.ctx.armed_mask = 0
        self.ctx.command_source = 'NONE'
        self.transition_to(SafetyStateId.DISARMED, 'Operator cleared faults -> DISARMED')
        return True, 'Faults cleared; system remains DISARMED'

    def set_speed_profile(self, profile: SpeedProfileId) -> Tuple[bool, str]:
        if self.ctx.state not in (
            SafetyStateId.DISARMED,
            SafetyStateId.WAIT_FOR_ARMING,
            SafetyStateId.READY,
            SafetyStateId.PAUSED,
        ):
            return False, f'Cannot change speed profile while in {self.ctx.state.name}'
        self.ctx.profile_id = profile
        name, vel, acc = SPEED_PROFILE_SPECS[profile]
        return True, f'Speed profile set to {name} ({vel:.1f} deg/s, {acc:.1f} deg/s^2)'


class HardwareSafetyManagerNode(Node):
    """ROS 2 Safety Supervisor wrapping HardwareSafetyStateMachine."""

    def __init__(self, **kwargs) -> None:
        super().__init__('hardware_safety_manager', **kwargs)

        self.declare_parameter('arm_max_master_delta_deg', 2.0)
        self.declare_parameter('require_validated_calibration_for_motion', False)
        self.declare_parameter('arm_joint_mask', 1)  # Default J1 only (1=J1, 2=J2, 4=J3, 7=all 3)
        self.declare_parameter('default_command_source', 'NONE')
        self.declare_parameter('default_speed_profile', 'COMMISSIONING')
        self.declare_parameter('command_timeout_ms', 600)
        self.declare_parameter('commissioning_envelope_deg', [15.0, 15.0, 15.0])
        self.declare_parameter('master_stale_timeout_ms', 600)
        self.declare_parameter('slave_feedback_timeout_ms', 600)

        self._fsm = HardwareSafetyStateMachine(
            arm_max_master_delta_deg=float(self.get_parameter('arm_max_master_delta_deg').value),
            require_validated_cal=bool(self.get_parameter('require_validated_calibration_for_motion').value),
        )
        prof_name = str(self.get_parameter('default_speed_profile').value).upper()
        self._fsm.ctx.profile_id = getattr(SpeedProfileId, prof_name, SpeedProfileId.COMMISSIONING)
        self._fsm.complete_boot()
        self._watchdog_ms = int(self.get_parameter('command_timeout_ms').value)
        self._envelope_deg = [float(v) for v in self.get_parameter('commissioning_envelope_deg').value]
        self._master_timeout_s = float(self.get_parameter('master_stale_timeout_ms').value) / 1000.0
        self._slave_timeout_s = float(self.get_parameter('slave_feedback_timeout_ms').value) / 1000.0

        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
        rt_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)

        self._safety_pub = self.create_publisher(SafetyState, '/hardware/safety_state', qos)
        self._detail_pub = self.create_publisher(String, '/hardware/safety_state_detail', qos)
        self._hb_pub = self.create_publisher(String, '/safety/heartbeat', qos)
        self._slave_raw_pub = self.create_publisher(String, '/physical_slave/raw_command', qos)

        self.create_subscription(HardwareStatus, '/hardware/esp32_master/status', self._on_master_hw, qos)
        self.create_subscription(HardwareStatus, '/hardware/esp32_slave/status', self._on_slave_hw, qos)
        self.create_subscription(String, '/physical_master/telemetry', self._on_master_telem, rt_qos)
        self.create_subscription(String, '/physical_slave/telemetry', self._on_slave_telem, rt_qos)
        self.create_subscription(String, '/hardware/esp32_slave/pose_report', self._on_pose_report, qos)

        # Operator commissioning services
        self.create_service(Trigger, '/commissioning/hardware_check', self._srv_hw_check)
        self.create_service(Trigger, '/commissioning/read_slave_pose', self._srv_read_pose)
        self.create_service(Trigger, '/commissioning/capture_slave_home', self._srv_capture_slave_home)
        self.create_service(SetArmState, '/commissioning/arm', self._srv_arm)
        self.create_service(SetBool, '/commissioning/enable_teleop', self._srv_enable_teleop)
        self.create_service(Trigger, '/commissioning/disarm', self._srv_disarm)
        self.create_service(TriggerEStop, '/commissioning/trigger_estop', self._srv_estop)
        self.create_service(Trigger, '/commissioning/clear_fault', self._srv_clear_fault)

        # Service clients for Master arm lock
        self._master_lock_client = self.create_client(SetBool, '/physical_master/set_arm_lock')

        self._master_hw: Optional[HardwareStatus] = None
        self._slave_hw: Optional[HardwareStatus] = None
        self._master_telem_mono: float = 0.0
        self._slave_telem_mono: float = 0.0
        self._seq: int = 0

        self.create_timer(0.1, self._on_supervise_tick)  # 10 Hz supervision
        self.get_logger().info('HardwareSafetyManager ready (13-state FSM, DISARMED by default)')

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def _send_slave_raw(self, payload: str) -> None:
        msg = String()
        msg.data = payload
        self._slave_raw_pub.publish(msg)

    def _set_master_arm_lock(self, locked: bool) -> None:
        if self._master_lock_client.service_is_ready():
            req = SetBool.Request()
            req.data = locked
            self._master_lock_client.call_async(req)

    def _on_master_hw(self, msg: HardwareStatus) -> None:
        self._master_hw = msg
        self._fsm.ctx.master_connected = msg.state in (
            HardwareStatus.STATE_CONNECTED,
            HardwareStatus.STATE_READY,
        )

    def _on_slave_hw(self, msg: HardwareStatus) -> None:
        self._slave_hw = msg
        self._fsm.ctx.slave_connected = msg.state != HardwareStatus.STATE_DISCONNECTED

    def _on_master_telem(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self._master_telem_mono = time.monotonic()
            self._fsm.ctx.master_home_captured = bool(data.get('cal_valid', False))
            rel = [abs(float(v)) for v in data.get('rel_deg', [0.0, 0.0, 0.0])]
            self._fsm.ctx.master_max_delta_deg = max(rel) if rel else 0.0
        except Exception:
            pass

    def _on_slave_telem(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self._slave_telem_mono = time.monotonic()
            self._fsm.ctx.slave_feedback_valid = bool(data.get('has_valid_feedback', False))
            self._fsm.ctx.calibration_validated_mask = int(data.get('cal_mask', 0))
            slave_state = SafetyStateId(int(data.get('state_id', 2)))
            slave_faults = data.get('active_faults', [])
            armed_mask = int(data.get('armed_mask', 0))
            self._fsm.ctx.pca_ok = 'PCA_MISSING' not in slave_faults
            home_arr = data.get('slave_home_deg', [None, None, None])
            if all(v is not None for v in home_arr):
                self._fsm.ctx.slave_home_captured = True

            if slave_state == SafetyStateId.ESTOP:
                self._fsm.ctx.hardware_estop = True
                self._fsm.transition_to(SafetyStateId.ESTOP, 'Slave reported ESTOP')
            elif slave_state == SafetyStateId.FAULT or slave_faults:
                for fc in slave_faults:
                    self._fsm.raise_fault(f'SLAVE_{fc}')
            elif slave_state == SafetyStateId.READY and self._fsm.ctx.state == SafetyStateId.ARMING:
                self._fsm.confirm_armed_ready(armed_mask)
            else:
                self._fsm.ctx.armed_mask = armed_mask
        except Exception:
            pass

    def _on_pose_report(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self._fsm.complete_read_pose(bool(data.get('valid', False)))
        except Exception:
            pass

    def _on_supervise_tick(self) -> None:
        now_m = time.monotonic()
        ctx = self._fsm.ctx

        # Watchdog supervision on Jetson side
        if ctx.state in (SafetyStateId.ARMING, SafetyStateId.READY, SafetyStateId.TELEOPERATION):
            if self._slave_telem_mono > 0.0 and (now_m - self._slave_telem_mono) > self._slave_timeout_s:
                self._fsm.raise_fault('JETSON_SLAVE_FB_TIMEOUT')
                self._send_slave_raw(f'DISARM_REQUEST,{self._next_seq()}')
                self._set_master_arm_lock(False)
            if ctx.state == SafetyStateId.TELEOPERATION and ctx.command_source == 'PHYSICAL_TELEOP':
                if self._master_telem_mono > 0.0 and (now_m - self._master_telem_mono) > self._master_timeout_s:
                    self._fsm.raise_fault('JETSON_MASTER_TIMEOUT')
                    self._send_slave_raw(f'ENABLE_TELEOP,{self._next_seq()},0')

        # Publish standard surgisuture_interfaces/SafetyState
        st = SafetyState()
        st.header.stamp = self.get_clock().now().to_msg()
        if ctx.state == SafetyStateId.ESTOP:
            st.mode = SafetyState.MODE_ESTOP
        elif ctx.state == SafetyStateId.FAULT:
            st.mode = SafetyState.MODE_FAULT
        elif ctx.state == SafetyStateId.TELEOPERATION:
            st.mode = SafetyState.MODE_TELEOP_SUPERVISED
        else:
            st.mode = SafetyState.MODE_DISARMED
        st.software_estop_active = ctx.software_estop
        st.hardware_estop_active = ctx.hardware_estop
        st.motion_permitted = (ctx.state == SafetyStateId.TELEOPERATION and not ctx.active_faults)
        st.calibration_valid = ctx.slave_home_captured and ctx.slave_feedback_valid
        st.active_faults = list(ctx.active_faults)
        self._safety_pub.publish(st)

        # Publish rich 13-state detail JSON
        detail = {
            'state_id': int(ctx.state),
            'state_name': ctx.state.name,
            'pca_ok': ctx.pca_ok,
            'slave_connected': ctx.slave_connected,
            'master_connected': ctx.master_connected,
            'slave_feedback_valid': ctx.slave_feedback_valid,
            'slave_pose_captured': ctx.slave_pose_captured,
            'slave_home_captured': ctx.slave_home_captured,
            'master_home_captured': ctx.master_home_captured,
            'master_max_delta_deg': round(ctx.master_max_delta_deg, 3),
            'armed_mask': ctx.armed_mask,
            'active_joint_mask': ctx.active_joint_mask,
            'profile_id': int(ctx.profile_id),
            'profile_name': SPEED_PROFILE_SPECS[ctx.profile_id][0],
            'command_source': ctx.command_source,
            'active_faults': list(ctx.active_faults),
            'reason': ctx.last_transition_reason,
        }
        dmsg = String()
        dmsg.data = json.dumps(detail)
        self._detail_pub.publish(dmsg)
        self._hb_pub.publish(dmsg)

    # ------------------------------------------------------------------
    # Operator Commissioning Services
    # ------------------------------------------------------------------
    def _srv_hw_check(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._send_slave_raw(f'HW_CHECK,{self._next_seq()}')
        ok, msg = self._fsm.evaluate_hardware_check(
            slave_connected=self._fsm.ctx.slave_connected,
            pca_ok=self._fsm.ctx.pca_ok,
            feedback_valid=self._fsm.ctx.slave_feedback_valid,
            hw_estop=self._fsm.ctx.hardware_estop,
        )
        if ok:
            # Synchronize ESP32 Slave watchdog, speed profile, and temporary commissioning envelope
            self._send_slave_raw(f'SET_WATCHDOG,{self._next_seq()},{self._watchdog_ms},0')
            self._send_slave_raw(f'SET_PROFILE,{self._next_seq()},{int(self._fsm.ctx.profile_id)}')
            for j_idx in range(min(3, len(self._envelope_deg))):
                self._send_slave_raw(f'SET_ENVELOPE,{self._next_seq()},{j_idx},{self._envelope_deg[j_idx]:.1f}')
        res.success = ok
        res.message = msg
        return res

    def _srv_read_pose(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, msg = self._fsm.begin_read_pose()
        if ok:
            self._send_slave_raw(f'READ_POSE,{self._next_seq()}')
        res.success = ok
        res.message = msg
        return res

    def _srv_capture_slave_home(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, msg = self._fsm.capture_slave_home()
        if ok:
            self._send_slave_raw(f'CAPTURE_SLAVE_HOME,{self._next_seq()}')
        res.success = ok
        res.message = msg
        return res

    def _srv_arm(self, req: SetArmState.Request, res: SetArmState.Response) -> SetArmState.Response:
        if not req.arm:
            ok, msg = self._fsm.disarm('Operator requested disarm via SetArmState')
            self._send_slave_raw(f'DISARM_REQUEST,{self._next_seq()}')
            self._set_master_arm_lock(False)
            res.success = ok
            res.servos_armed = False
            res.message = msg
            return res

        mask = int(self.get_parameter('arm_joint_mask').value) & 0x07
        ok, msg = self._fsm.request_arm(
            joint_mask=mask,
            operator_confirmed=bool(req.operator_confirmed),
            require_master=False,
        )
        if ok:
            self._set_master_arm_lock(True)
            self._send_slave_raw(f'ARM_REQUEST,{self._next_seq()},{mask},1')
        res.success = ok
        res.servos_armed = ok
        res.message = msg
        return res

    def _srv_enable_teleop(self, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        src = str(self.get_parameter('default_command_source').value).upper()
        if src == 'NONE':
            src = 'PHYSICAL_TELEOP'
        ok, msg = self._fsm.enable_teleoperation(bool(req.data), command_source=src)
        if ok:
            self._send_slave_raw(f'ENABLE_TELEOP,{self._next_seq()},{1 if req.data else 0}')
        res.success = ok
        res.message = msg
        return res

    def _srv_disarm(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, msg = self._fsm.disarm('Operator called /commissioning/disarm')
        self._send_slave_raw(f'DISARM_REQUEST,{self._next_seq()}')
        self._set_master_arm_lock(False)
        res.success = ok
        res.message = msg
        return res

    def _srv_estop(self, req: TriggerEStop.Request, res: TriggerEStop.Response) -> TriggerEStop.Response:
        ok, msg = self._fsm.trigger_estop(bool(req.engage), req.reason)
        self._send_slave_raw(f'ESTOP,{self._next_seq()},{1 if req.engage else 0}')
        if req.engage:
            self._set_master_arm_lock(False)
        res.success = ok
        res.message = msg
        res.current_mode = SafetyState.MODE_ESTOP if req.engage else SafetyState.MODE_DISARMED
        return res

    def _srv_clear_fault(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, msg = self._fsm.clear_faults()
        if ok:
            self._send_slave_raw(f'DISARM_REQUEST,{self._next_seq()}')
            self._send_slave_raw(f'FAULT_CLEAR,{self._next_seq()}')
            self._set_master_arm_lock(False)
        res.success = ok
        res.message = msg
        return res


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = HardwareSafetyManagerNode()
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
