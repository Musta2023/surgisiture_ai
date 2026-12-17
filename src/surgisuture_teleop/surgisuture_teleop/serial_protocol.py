"""Shared CRC16-CCITT framed serial protocol codec & safety enums for SURGISUTURE AI 3-DOF hardware."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math
import os
from typing import Dict, List, Optional, Tuple


class SafetyStateId(IntEnum):
    """13-state safety FSM shared identically between ESP32 Slave firmware and Jetson ROS 2."""

    BOOT = 0
    HARDWARE_CHECK = 1
    DISARMED = 2
    READ_CURRENT_POSE = 3
    CALIBRATION = 4
    HOME_CAPTURED = 5
    WAIT_FOR_ARMING = 6
    ARMING = 7
    READY = 8
    TELEOPERATION = 9
    PAUSED = 10
    FAULT = 11
    ESTOP = 12


class SpeedProfileId(IntEnum):
    """Progressive commissioning speed profiles (Section 9)."""

    ULTRA_SLOW = 0      # 2 deg/s,  5 deg/s^2
    COMMISSIONING = 1   # 5 deg/s, 10 deg/s^2 (default)
    SLOW = 2            # 10 deg/s, 20 deg/s^2
    NORMAL_TEST = 3     # 15 deg/s, 25 deg/s^2 (provisional)


SPEED_PROFILE_SPECS: Dict[SpeedProfileId, Tuple[str, float, float]] = {
    SpeedProfileId.ULTRA_SLOW: ('ULTRA_SLOW', 2.0, 5.0),
    SpeedProfileId.COMMISSIONING: ('COMMISSIONING', 5.0, 10.0),
    SpeedProfileId.SLOW: ('SLOW', 10.0, 20.0),
    SpeedProfileId.NORMAL_TEST: ('NORMAL_TEST', 15.0, 25.0),
}


class FaultBits(IntEnum):
    PCA_MISSING = 0x0001
    ADC_J1 = 0x0002
    ADC_J2 = 0x0004
    ADC_J3 = 0x0008
    WATCHDOG = 0x0010
    TRACKING_ERR = 0x0020
    VEL_RUNAWAY = 0x0040
    BUMPLESS_JUMP = 0x0080
    ESTOP = 0x0100
    POSE_UNSTABLE = 0x0200
    LIMIT_VIOLATION = 0x0400
    SERIAL_CRC = 0x0800
    ADC_J6 = 0x1000


def decode_fault_bits(mask: int) -> List[str]:
    """Return human-readable fault names for every set bit in fault_hex."""
    out: List[str] = []
    for bit in FaultBits:
        if mask & int(bit):
            out.append(bit.name)
    return out


def compute_crc16_ccitt(payload: str) -> int:
    """Compute standard CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF).

    Check vector: compute_crc16_ccitt('123456789') == 0x29B1.
    """
    crc = 0xFFFF
    for byte in payload.encode('ascii', errors='ignore'):
        crc ^= (byte << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(payload: str) -> str:
    """Wrap ASCII payload into $<payload>*<CRC16_HEX>\\n."""
    crc = compute_crc16_ccitt(payload)
    return f'${payload}*{crc:04X}\n'


def decode_frame(raw_line: str) -> Tuple[Optional[str], Optional[str]]:
    """Validate $<payload>*<CRC16> framing and return (payload, error_code)."""
    line = raw_line.strip()
    if not line:
        return None, 'empty'
    if not line.startswith('$') or '*' not in line:
        return None, 'malformed_framing'
    star_idx = line.rfind('*')
    crc_str = line[star_idx + 1:]
    if len(crc_str) != 4:
        return None, 'bad_crc_len'
    try:
        rx_crc = int(crc_str, 16)
    except ValueError:
        return None, 'bad_crc_hex'
    payload = line[1:star_idx]
    if compute_crc16_ccitt(payload) != rx_crc:
        return None, 'crc_mismatch'
    return payload, None


def _parse_float_or_nan(tok: str) -> float:
    if tok.upper() in ('NAN', 'INF', '-INF'):
        return math.nan
    return float(tok)


@dataclass
class MasterStateFrame:
    seq: int
    esp_us: int
    rel_deg: List[float]       # 3 elements: J1, J2, J3 relative to Master HOME (deg)
    mv: List[int]              # 3 elements: millivolts
    raw_adc: List[int]         # 3 elements: 12-bit raw ADC
    cal_valid: bool
    sat_mask: int
    flags: int
    rx_mono_ns: int = 0
    rx_wall_ns: int = 0


@dataclass
class SlaveFeedbackFrame:
    seq: int
    esp_us: int
    state_id: SafetyStateId
    armed_mask: int
    fault_mask: int
    mv: List[int]              # 3 elements: J1(GPIO26), J2(GPIO25), J3(GPIO33)
    meas_deg: List[float]      # 3 elements: servo shaft angle (deg), NaN if invalid
    setpoint_deg: List[float]  # 3 elements: ramped setpoint (deg), NaN if uninitialized
    pwm_us: List[int]          # 3 elements: applied PWM (us), 0 when inhibited
    vel_deg_s: List[float]     # 3 elements: measured velocity (deg/s)
    cal_mask: int
    rx_mono_ns: int = 0
    rx_wall_ns: int = 0


@dataclass
class HardwareStatusFrame:
    role: str                  # 'MASTER' or 'SLAVE'
    fw_version: str
    seq: int
    state_id: int
    # Master fields
    cal_valid: bool = False
    sat_mask: int = 0
    flags: int = 0
    rate_hz: float = 0.0
    # Slave fields
    i2c_addr: int = 0x40
    pca_ok: bool = False
    armed_mask: int = 0
    fault_mask: int = 0
    estop_active: bool = False
    watchdog_ms: int = 250
    profile_id: int = 1
    crc_errors: int = 0


@dataclass
class PoseReportFrame:
    seq: int
    valid: bool
    mean_v: List[float]
    median_v: List[float]
    std_v: List[float]
    est_angle_deg: List[float]


def parse_master_state(payload: str, rx_mono_ns: int = 0, rx_wall_ns: int = 0) -> Optional[MasterStateFrame]:
    """Parse both 3-DOF (15-field: J1,J2,J3) and 4-DOF (18-field: J1,J2,J3,J6) $MASTER_STATE frames."""
    parts = payload.split(',')
    if parts[0] != 'MASTER_STATE' or len(parts) not in (15, 18):
        return None
    n = 3 if len(parts) == 15 else 4
    try:
        return MasterStateFrame(
            seq=int(parts[1]),
            esp_us=int(parts[2]),
            rel_deg=[float(parts[3 + i]) for i in range(n)],
            mv=[int(parts[3 + n + i]) for i in range(n)],
            raw_adc=[int(parts[3 + 2 * n + i]) for i in range(n)],
            cal_valid=(int(parts[3 + 3 * n]) != 0),
            sat_mask=int(parts[3 + 3 * n + 1], 16),
            flags=int(parts[3 + 3 * n + 2], 16),
            rx_mono_ns=rx_mono_ns,
            rx_wall_ns=rx_wall_ns,
        )
    except ValueError:
        return None


def parse_slave_feedback(payload: str, rx_mono_ns: int = 0, rx_wall_ns: int = 0) -> Optional[SlaveFeedbackFrame]:
    """Parse both 3-DOF (22-field: J1,J2,J3) and 4-DOF (27-field: J1,J2,J3,J6) $SLAVE_FEEDBACK frames."""
    parts = payload.split(',')
    if parts[0] != 'SLAVE_FEEDBACK' or len(parts) not in (22, 27):
        return None
    n = 3 if len(parts) == 22 else 4
    try:
        state_val = int(parts[3])
        state_enum = SafetyStateId(state_val) if state_val in SafetyStateId._value2member_map_ else SafetyStateId.FAULT
        o_mv = 6
        o_meas = o_mv + n
        o_set = o_meas + n
        o_pwm = o_set + n
        o_vel = o_pwm + n
        o_cal = o_vel + n
        return SlaveFeedbackFrame(
            seq=int(parts[1]),
            esp_us=int(parts[2]),
            state_id=state_enum,
            armed_mask=int(parts[4]),
            fault_mask=int(parts[5], 16),
            mv=[int(parts[o_mv + i]) for i in range(n)],
            meas_deg=[_parse_float_or_nan(parts[o_meas + i]) for i in range(n)],
            setpoint_deg=[_parse_float_or_nan(parts[o_set + i]) for i in range(n)],
            pwm_us=[int(parts[o_pwm + i]) for i in range(n)],
            vel_deg_s=[float(parts[o_vel + i]) for i in range(n)],
            cal_mask=int(parts[o_cal]),
            rx_mono_ns=rx_mono_ns,
            rx_wall_ns=rx_wall_ns,
        )
    except ValueError:
        return None


def parse_hardware_status(payload: str) -> Optional[HardwareStatusFrame]:
    parts = payload.split(',')
    if len(parts) < 6 or parts[0] != 'HARDWARE_STATUS':
        return None
    role = parts[1].upper()
    try:
        if role == 'MASTER' and len(parts) == 10:
            return HardwareStatusFrame(
                role='MASTER',
                fw_version=parts[2],
                seq=int(parts[3]),
                state_id=int(parts[4]),
                cal_valid=(int(parts[5]) != 0),
                sat_mask=int(parts[6], 16),
                flags=int(parts[7], 16),
                rate_hz=float(parts[8]),
                crc_errors=int(parts[9]),
            )
        if role == 'SLAVE' and len(parts) == 13:
            return HardwareStatusFrame(
                role='SLAVE',
                fw_version=parts[2],
                seq=int(parts[3]),
                state_id=int(parts[4]),
                i2c_addr=int(parts[5], 16),
                pca_ok=(int(parts[6]) != 0),
                armed_mask=int(parts[7]),
                fault_mask=int(parts[8], 16),
                estop_active=(int(parts[9]) != 0),
                crc_errors=int(parts[10]),
                watchdog_ms=int(parts[11]),
                profile_id=int(parts[12]),
            )
    except ValueError:
        return None
    return None


def parse_pose_report(payload: str) -> Optional[PoseReportFrame]:
    """Parse both 3-DOF (15-field) and 4-DOF (19-field) $POSE_REPORT frames."""
    parts = payload.split(',')
    if parts[0] != 'POSE_REPORT' or len(parts) not in (15, 19):
        return None
    n = 3 if len(parts) == 15 else 4
    try:
        return PoseReportFrame(
            seq=int(parts[1]),
            valid=(int(parts[2]) != 0),
            mean_v=[float(parts[3 + 4 * i]) for i in range(n)],
            median_v=[float(parts[4 + 4 * i]) for i in range(n)],
            std_v=[float(parts[5 + 4 * i]) for i in range(n)],
            est_angle_deg=[_parse_float_or_nan(parts[6 + 4 * i]) for i in range(n)],
        )
    except ValueError:
        return None


def resolve_serial_port(preferred_persistent: str, fallback_port: str) -> Optional[str]:
    """Prefer persistent /dev/serial/by-path symlink when present, falling back to ttyUSBx."""
    if preferred_persistent and os.path.exists(preferred_persistent):
        return os.path.realpath(preferred_persistent)
    if fallback_port and os.path.exists(fallback_port):
        return fallback_port
    return None


def build_slave_command_frame(
    seq: int,
    active_mask: int,
    targets_deg: List[float],
    profile_id: int = int(SpeedProfileId.COMMISSIONING),
    control_mode: int = 0,
) -> str:
    """Build CRC16-framed $SLAVE_COMMAND for either 3-DOF [J1,J2,J3] or 4-DOF [J1,J2,J3,J6]."""
    n = len(targets_deg)
    if n not in (3, 4):
        raise ValueError(f'Expected 3 or 4 target angles, got {n}')
    mask_bits = 0x07 if n == 3 else 0x0F
    targets_str = ','.join(f'{float(t):.2f}' for t in targets_deg)
    payload = (
        f'SLAVE_COMMAND,{int(seq)},{int(active_mask) & mask_bits},'
        f'{targets_str},{int(profile_id)},{int(control_mode)}'
    )
    return encode_frame(payload)
