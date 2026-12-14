#!/usr/bin/env python3
"""Jetson ROS 2 Physical 3-DOF Master Serial Bridge Node.

Interfaces with ESP32_Master_3DOF.ino over USB Serial (115200 baud, CRC16-CCITT).
Enforces explicit device identification (HARDWARE_STATUS,MASTER) so Master and
Slave boards can never be confused even if ttyUSB numbering swaps.

Published Topics (strictly J1, J2, J3 — never fabricates J4..J6):
  - /physical_master/joint_states          (sensor_msgs/JointState, radians)
  - /master/joint_states                   (sensor_msgs/JointState, radians)
  - /physical_master/telemetry             (std_msgs/String JSON, 50 Hz)
  - /hardware/esp32_master/status          (surgisuture_interfaces/HardwareStatus, 10 Hz)
  - /hardware/esp32_master/calibration_status (std_msgs/String JSON)

Services:
  - /physical_master/capture_home          (std_srvs/Trigger)
  - /physical_master/reset_calibration     (std_srvs/Trigger)
  - /physical_master/set_arm_lock          (std_srvs/SetBool)
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
import serial
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from surgisuture_interfaces.msg import HardwareStatus

from surgisuture_teleop.serial_protocol import (
    HardwareStatusFrame,
    MasterStateFrame,
    decode_frame,
    encode_frame,
    parse_hardware_status,
    parse_master_state,
    resolve_serial_port,
)

ACTIVE_JOINTS: List[str] = ['joint_1', 'joint_2', 'joint_3']


class MasterSerialBridge(Node):
    """Non-blocking ROS 2 driver for ESP32_Master_3DOF.ino."""

    def __init__(self, **kwargs) -> None:
        super().__init__('physical_master_serial_bridge', **kwargs)

        self.declare_parameter('master_serial_port', '/dev/ttyUSB0')
        self.declare_parameter(
            'master_persistent_port',
            '/dev/serial/by-path/platform-3610000.usb-usb-0:2.4:1.0-port0',
        )
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('require_device_id_verification', True)
        self.declare_parameter('reconnect_interval_sec', 1.0)
        self.declare_parameter('master_stale_timeout_ms', 250)

        self._fallback_port = str(self.get_parameter('master_serial_port').value)
        self._persistent_port = str(self.get_parameter('master_persistent_port').value)
        self._baud_rate = int(self.get_parameter('baud_rate').value)
        self._require_id = bool(self.get_parameter('require_device_id_verification').value)
        self._reconnect_sec = float(self.get_parameter('reconnect_interval_sec').value)
        self._stale_timeout_sec = max(0.05, float(self.get_parameter('master_stale_timeout_ms').value) / 1000.0)

        rt_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._js_pub = self.create_publisher(JointState, '/physical_master/joint_states', rt_qos)
        self._legacy_js_pub = self.create_publisher(JointState, '/master/joint_states', rt_qos)
        self._telem_pub = self.create_publisher(String, '/physical_master/telemetry', rt_qos)
        self._status_pub = self.create_publisher(HardwareStatus, '/hardware/esp32_master/status', status_qos)
        self._cal_pub = self.create_publisher(String, '/hardware/esp32_master/calibration_status', status_qos)

        self.create_service(Trigger, '/physical_master/capture_home', self._srv_capture_home)
        self.create_service(Trigger, '/physical_master/reset_calibration', self._srv_reset_cal)
        self.create_service(SetBool, '/physical_master/set_arm_lock', self._srv_set_arm_lock)

        self._lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None
        self._connected_port: str = ''
        self._id_verified: bool = False
        self._wrong_device_role: str = ''
        self._latest_state: Optional[MasterStateFrame] = None
        self._latest_hw: Optional[HardwareStatusFrame] = None
        self._latest_cal_payload: str = ''
        self._last_fault: str = ''
        self._tx_seq: int = 0
        self._last_rx_seq: int = -1
        self._dropped_frames: int = 0
        self._crc_errors: int = 0
        self._meas_rate_hz: float = 0.0
        self._prev_rx_mono: float = 0.0

        self._cal_event = threading.Event()
        self._cal_ok: bool = False
        self._cal_msg: str = ''

        self._stop_event = threading.Event()
        self._reader_thread = threading.Thread(
            target=self._serial_loop, name='master_serial_reader', daemon=True
        )
        self._reader_thread.start()

        self._status_timer = self.create_timer(0.1, self._publish_status)

        self.get_logger().info(
            f'MasterSerialBridge started (persistent={self._persistent_port}, fallback={self._fallback_port}, '
            f'baud={self._baud_rate}, active_joints={ACTIVE_JOINTS})'
        )

    def _send_cmd(self, payload: str) -> bool:
        frame = encode_frame(payload).encode('ascii')
        with self._lock:
            ser = self._ser
            if ser is None or not ser.is_open:
                return False
            try:
                ser.write(frame)
                ser.flush()
                return True
            except Exception as exc:
                self.get_logger().error(f'Master serial write error: {exc}')
                return False

    def _next_seq(self) -> int:
        with self._lock:
            self._tx_seq += 1
            return self._tx_seq

    def _close_locked(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
            self._connected_port = ''
            self._id_verified = False

    def _handle_payload(self, payload: str, rx_mono_ns: int, rx_wall_ns: int) -> None:
        if payload.startswith('HARDWARE_STATUS,'):
            hw = parse_hardware_status(payload)
            if hw is not None:
                with self._lock:
                    if hw.role == 'MASTER':
                        self._id_verified = True
                        self._wrong_device_role = ''
                        self._latest_hw = hw
                    else:
                        self._id_verified = False
                        self._wrong_device_role = hw.role
                        self.get_logger().error(
                            f'DEVICE MISMATCH on Master port ({self._connected_port}): '
                            f'received role={hw.role} instead of MASTER! Refusing data.'
                        )
            return

        if payload.startswith('CALIBRATION_STATUS,MASTER,'):
            self._latest_cal_payload = payload
            parts = payload.split(',')
            cal_info: Dict[str, object] = {'raw': payload}
            if len(parts) == 9:
                try:
                    cal_info = {
                        'role': 'MASTER',
                        'cal_valid': int(parts[2]) != 0,
                        'zero_mv': [int(parts[3]), int(parts[4]), int(parts[5])],
                        'deg_per_volt': [float(parts[6]), float(parts[7]), float(parts[8])],
                    }
                except ValueError:
                    pass
            msg = String()
            msg.data = json.dumps(cal_info)
            self._cal_pub.publish(msg)
            self._cal_ok = bool(cal_info.get('cal_valid', False))
            self._cal_msg = payload
            self._cal_event.set()
            return

        if payload.startswith('FAULT,MASTER,'):
            self._last_fault = payload
            self.get_logger().warn(f'Master ESP32 fault/rejection: {payload}')
            self._cal_ok = False
            self._cal_msg = payload
            self._cal_event.set()
            return

        if payload.startswith('MASTER_STATE,'):
            if self._require_id and not self._id_verified:
                return
            frame = parse_master_state(payload, rx_mono_ns=rx_mono_ns, rx_wall_ns=rx_wall_ns)
            if frame is None:
                with self._lock:
                    self._crc_errors += 1
                return
            now_m = rx_mono_ns * 1e-9
            with self._lock:
                if self._last_rx_seq >= 0 and frame.seq > self._last_rx_seq + 1:
                    self._dropped_frames += (frame.seq - self._last_rx_seq - 1)
                self._last_rx_seq = frame.seq
                if self._prev_rx_mono > 0.0:
                    dt = now_m - self._prev_rx_mono
                    if dt > 1e-4:
                        inst = 1.0 / dt
                        self._meas_rate_hz = inst if self._meas_rate_hz <= 0.0 else (0.85 * self._meas_rate_hz + 0.15 * inst)
                self._prev_rx_mono = now_m
                self._latest_state = frame

            self._publish_master_state(frame)

    def _publish_master_state(self, frame: MasterStateFrame) -> None:
        stamp = self.get_clock().now().to_msg()
        rad_vals = [math.radians(a) for a in frame.rel_deg]

        js = JointState()
        js.header.stamp = stamp
        js.name = list(ACTIVE_JOINTS)
        js.position = rad_vals
        self._js_pub.publish(js)
        self._legacy_js_pub.publish(js)

        telem = {
            'seq': frame.seq,
            'esp_us': frame.esp_us,
            'rx_mono_ns': frame.rx_mono_ns,
            'rx_wall_ns': frame.rx_wall_ns,
            'joint_names': ACTIVE_JOINTS,
            'rel_deg': frame.rel_deg,
            'rel_rad': rad_vals,
            'mv': frame.mv,
            'raw_adc': frame.raw_adc,
            'cal_valid': frame.cal_valid,
            'sat_mask': frame.sat_mask,
            'flags': frame.flags,
        }
        msg = String()
        msg.data = json.dumps(telem)
        self._telem_pub.publish(msg)

    def _serial_loop(self) -> None:
        rx_buf = bytearray()
        last_warn = 0.0
        while not self._stop_event.is_set():
            with self._lock:
                ser = self._ser
            if ser is None or not ser.is_open:
                port = resolve_serial_port(self._persistent_port, self._fallback_port)
                if port is None:
                    now = time.monotonic()
                    if now - last_warn > 5.0:
                        self.get_logger().warn(
                            f'Waiting for Master ESP32 ({self._persistent_port} / {self._fallback_port})...'
                        )
                        last_warn = now
                    self._stop_event.wait(self._reconnect_sec)
                    continue
                try:
                    new_ser = serial.Serial(
                        port=port,
                        baudrate=self._baud_rate,
                        timeout=0.02,
                        write_timeout=0.2,
                    )
                    new_ser.reset_input_buffer()
                    rx_buf.clear()
                    with self._lock:
                        self._ser = new_ser
                        self._connected_port = port
                        self._id_verified = not self._require_id
                        self._wrong_device_role = ''
                        self._last_rx_seq = -1
                    self.get_logger().info(f'Opened Master serial port {port} @ {self._baud_rate}; requesting ID...')
                    time.sleep(0.15)
                    self._send_cmd(f'ID_REQ,{self._next_seq()}')
                except Exception as exc:
                    now = time.monotonic()
                    if now - last_warn > 5.0:
                        self.get_logger().warn(f'Cannot open Master port {port}: {exc}')
                        last_warn = now
                    self._stop_event.wait(self._reconnect_sec)
                    continue

            try:
                with self._lock:
                    active_ser = self._ser
                if active_ser is None:
                    continue
                waiting = active_ser.in_waiting
                chunk = active_ser.read(waiting if waiting > 0 else 1)
                if not chunk:
                    continue
                rx_mono_ns = time.monotonic_ns()
                rx_wall_ns = time.time_ns()
                rx_buf.extend(chunk)
                if len(rx_buf) > 4096:
                    del rx_buf[:-512]
                while True:
                    nl = rx_buf.find(b'\n')
                    if nl < 0:
                        break
                    raw_line = bytes(rx_buf[:nl]).decode('ascii', errors='ignore').strip()
                    del rx_buf[:nl + 1]
                    if not raw_line:
                        continue
                    payload, err = decode_frame(raw_line)
                    if payload is not None:
                        self._handle_payload(payload, rx_mono_ns, rx_wall_ns)
                    elif err != 'empty':
                        with self._lock:
                            self._crc_errors += 1
            except (serial.SerialException, OSError) as exc:
                self.get_logger().warn(f'Master serial lost ({exc}); reconnecting...')
                with self._lock:
                    self._close_locked()
                rx_buf.clear()
                self._stop_event.wait(self._reconnect_sec)
            except Exception as exc:
                self.get_logger().error(f'Master serial reader error: {exc}')
                self._stop_event.wait(0.1)

    def _publish_status(self) -> None:
        now_m = time.monotonic()
        with self._lock:
            is_open = self._ser is not None and self._ser.is_open
            port = self._connected_port
            id_ok = self._id_verified
            wrong_role = self._wrong_device_role
            latest = self._latest_state
            dropped = self._dropped_frames
            crc_err = self._crc_errors
            rate = self._meas_rate_hz

        hw = HardwareStatus()
        hw.header.stamp = self.get_clock().now().to_msg()
        hw.device_id = f'esp32_master_3dof:{port}' if port else 'esp32_master_3dof'
        hw.role = HardwareStatus.ROLE_MASTER
        hw.servos_armed = False
        hw.last_sequence_id = latest.seq if latest is not None else 0
        hw.dropped_frames = dropped
        hw.crc_errors = crc_err
        hw.round_trip_ms = 0.0
        hw.update_rate_hz = float(rate)

        if not is_open:
            hw.state = HardwareStatus.STATE_DISCONNECTED
            hw.watchdog_triggered = True
            hw.status_message = 'Master serial port disconnected'
        elif wrong_role:
            hw.state = HardwareStatus.STATE_FAULT
            hw.watchdog_triggered = True
            hw.status_message = f'Wrong device connected (role={wrong_role}, expected MASTER)'
        elif not id_ok:
            hw.state = HardwareStatus.STATE_CONNECTED
            hw.watchdog_triggered = False
            hw.status_message = 'Waiting for MASTER device ID verification'
        elif latest is None or (now_m - latest.rx_mono_ns * 1e-9) > self._stale_timeout_sec:
            hw.state = HardwareStatus.STATE_FAULT
            hw.watchdog_triggered = True
            hw.status_message = 'Master telemetry stream stale/timeout'
        elif latest.sat_mask != 0:
            hw.state = HardwareStatus.STATE_FAULT
            hw.watchdog_triggered = False
            hw.status_message = f'Master ADC saturation detected (mask=0x{latest.sat_mask:02X})'
        elif not latest.cal_valid:
            hw.state = HardwareStatus.STATE_CONNECTED
            hw.watchdog_triggered = False
            hw.status_message = 'Master connected — HOME capture required'
        else:
            hw.state = HardwareStatus.STATE_READY
            hw.watchdog_triggered = False
            hw.status_message = 'Master 3-DOF stream OK'

        self._status_pub.publish(hw)

    def _srv_capture_home(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._cal_event.clear()
        self._cal_ok = False
        self._cal_msg = ''
        if not self._send_cmd(f'CAPTURE_HOME,{self._next_seq()}'):
            res.success = False
            res.message = 'Master ESP32 not connected'
            return res
        if not self._cal_event.wait(timeout=2.5):
            res.success = False
            res.message = 'Timed out waiting for Master HOME capture response'
            return res
        res.success = self._cal_ok
        res.message = self._cal_msg
        return res

    def _srv_reset_cal(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        if not self._send_cmd(f'RESET_CAL,{self._next_seq()}'):
            res.success = False
            res.message = 'Master ESP32 not connected'
            return res
        res.success = True
        res.message = 'Sent RESET_CAL to Master ESP32'
        return res

    def _srv_set_arm_lock(self, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        val = 1 if req.data else 0
        ok = self._send_cmd(f'SET_ARM_LOCK,{self._next_seq()},{val}')
        res.success = ok
        res.message = f'Master arm_lock={val}' if ok else 'Master ESP32 not connected'
        return res

    def destroy_node(self) -> None:
        self._stop_event.set()
        if self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)
        with self._lock:
            self._close_locked()
        super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = MasterSerialBridge()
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
