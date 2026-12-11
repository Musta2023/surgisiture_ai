"""Unit & real-PTY loopback integration tests for optimized master_teleop_node (V2 + V1)."""

import json
import math
import os
import pty
import termios
import threading
import time
import tty

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

from surgisuture_teleop.master_teleop_node import (
    DEFAULT_MAX_LIMITS_RAD,
    DEFAULT_MIN_LIMITS_RAD,
    MasterTeleopNode,
    TeleopMode,
    compute_crc8,
    compute_xor_checksum,
    map_master_deg_to_slave_rad,
    parse_master_packet,
    parse_v2_control_packet,
    parse_v2_raw_packet,
)


def _format_v1(vals):
    payload = 'M,' + ','.join(f'{v:.2f}' for v in vals)
    return f'{payload}*{compute_xor_checksum(payload):02X}\n'


def _format_v2_t(seq, esp_us, vals, cal_valid=1, flags=0x19):
    payload = (
        f'T,{seq},{esp_us},'
        + ','.join(f'{v:.2f}' for v in vals)
        + f',{cal_valid},{flags:02X}'
    )
    return f'{payload}*{compute_crc8(payload):02X}\n'


def _format_v2_r(seq, esp_us, adcs, mvs, raw_deg, scan_us=1450):
    payload = (
        f'R,{seq},{esp_us},'
        + ','.join(str(a) for a in adcs) + ','
        + ','.join(str(m) for m in mvs) + ','
        + ','.join(f'{v:.2f}' for v in raw_deg) + f',{scan_us}'
    )
    return f'{payload}*{compute_crc8(payload):02X}\n'


def test_v2_and_v1_packet_parsers():
    # V2 control frame
    t_line = _format_v2_t(42, 1234567, [1.5, -2.5, 30.0, 0.0, -10.25, 5.0], cal_valid=1, flags=0x19)
    frame, err = parse_v2_control_packet(t_line, rx_mono_ns=1000, rx_wall_ns=2000)
    assert err is None and frame is not None
    assert frame.seq == 42 and frame.esp_us == 1234567 and frame.cal_valid is True and frame.flags == 0x19
    assert frame.filtered_deg == [1.5, -2.5, 30.0, 0.0, -10.25, 5.0]

    # Corrupted V2 CRC rejected
    bad_f, bad_err = parse_v2_control_packet(t_line[:-3] + '00\n')
    assert bad_f is None and bad_err == 'bad_checksum'

    # V2 raw telemetry frame
    r_line = _format_v2_r(40, 1230000, [2000]*6, [1650]*6, [0.1]*6, scan_us=1380)
    r_frame, r_err = parse_v2_raw_packet(r_line)
    assert r_err is None and r_frame is not None
    assert r_frame.adc_scan_us == 1380 and r_frame.raw_adc == [2000]*6 and r_frame.mv == [1650]*6

    # Legacy V1 frame compatibility
    v1_vals, v1_err = parse_master_packet(_format_v1([0.0, 15.5, -30.25, 45.0, -10.0, 90.0]), require_checksum=True)
    assert v1_err is None and v1_vals == [0.0, 15.5, -30.25, 45.0, -10.0, 90.0]


def test_deg_to_rad_mapping_equation():
    dirs = [1.0, -1.0, 1.0, -1.0, 1.0, -1.0]
    res, clamped = map_master_deg_to_slave_rad(
        [0.0, 90.0, 150.0, 45.0, -120.0, 10.0],
        dirs,
        DEFAULT_MIN_LIMITS_RAD,
        DEFAULT_MAX_LIMITS_RAD,
    )
    assert math.isclose(res[0], 0.0, abs_tol=1e-6) and not clamped[0]
    assert math.isclose(res[1], -1.570796, abs_tol=1e-5)
    assert math.isclose(res[2], 2.094395, abs_tol=1e-5) and clamped[2]
    assert math.isclose(res[3], -math.pi / 4.0, abs_tol=1e-5)
    assert math.isclose(res[4], -1.570796, abs_tol=1e-5) and clamped[4]
    assert math.isclose(res[5], -math.radians(10.0), abs_tol=1e-5)

    # Straight-up vertical offset (J3 = -pi/2) + single conversion check
    res_up, _ = map_master_deg_to_slave_rad(
        [0.0, 0.0, 90.0, 0.0, 0.0, 0.0],
        [1.0] * 6,
        DEFAULT_MIN_LIMITS_RAD,
        DEFAULT_MAX_LIMITS_RAD,
        zero_offsets_rad=[0.0, 0.0, -math.pi / 2.0, 0.0, 0.0, 0.0],
    )
    assert math.isclose(res_up[2], 0.0, abs_tol=1e-5)


def test_pty_v2_100hz_safe_modes_and_sync_telemetry():
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    slave_path = os.ttyname(slave_fd)

    stop_emu = threading.Event()
    pause_tx = threading.Event()
    cal_received = threading.Event()
    state = {'angles': [0.0, 30.0, -20.0, 10.0, -15.0, 25.0], 'cal_valid': 0}

    def esp32_v2_emulator():
        os.set_blocking(master_fd, False)
        seq = 0
        t0 = time.monotonic()
        while not stop_emu.is_set():
            try:
                rx = os.read(master_fd, 64)
                if b'C' in rx or b'c' in rx:
                    cal_received.set()
                    state['cal_valid'] = 1
                    state['angles'] = [0.0, 30.0, -20.0, 10.0, -15.0, 25.0]
                    os.write(master_fd, b'ACK,CAL_OK,1.6510,1.6480,1.6550,1.6420,1.6600,1.6500,4.2\n')
            except BlockingIOError:
                pass
            except OSError:
                break
            if not pause_tx.is_set():
                seq += 1
                esp_us = int((time.monotonic() - t0) * 1e6)
                try:
                    os.write(master_fd, _format_v2_t(seq, esp_us, state['angles'], state['cal_valid']).encode('ascii'))
                    if seq % 10 == 0:
                        os.write(master_fd, _format_v2_r(seq, esp_us, [2048]*6, [1650]*6, state['angles'], 1420).encode('ascii'))
                except OSError:
                    break
            time.sleep(0.01)  # 100 Hz

    emu_thread = threading.Thread(target=esp32_v2_emulator, daemon=True)
    emu_thread.start()

    rclpy.init()
    node = None
    probe = None
    try:
        node = MasterTeleopNode(
            parameter_overrides=[
                Parameter('serial_port', Parameter.Type.STRING, slave_path),
                Parameter('publish_rate_hz', Parameter.Type.DOUBLE, 100.0),
                Parameter('controller_type', Parameter.Type.STRING, 'forward_position'),
                Parameter('dir_j2', Parameter.Type.DOUBLE, -1.0),
                Parameter('startup_ramp_sec', Parameter.Type.DOUBLE, 0.3),
                Parameter('max_joint_vel_rad_s', Parameter.Type.DOUBLE, 6.0),
                Parameter('zero_offsets_rad', Parameter.Type.DOUBLE_ARRAY, [0.0] * 6),
                Parameter('require_operator_arm', Parameter.Type.BOOL, True),
                Parameter('require_calibration', Parameter.Type.BOOL, True),
                Parameter('stale_packet_timeout_sec', Parameter.Type.DOUBLE, 0.20),
            ]
        )
        node._slave_q = [0.0] * 6
        node._slave_rx_mono = time.monotonic()

        probe = Node('teleop_v2_probe')
        fwd_msgs = []
        telem_msgs = []
        probe.create_subscription(Float64MultiArray, '/forward_position_controller/commands', fwd_msgs.append, 50)
        probe.create_subscription(String, '/master_teleop/sync_telemetry', telem_msgs.append, 50)

        cal_cli = probe.create_client(Trigger, '/calibrate_master_zero')
        arm_cli = probe.create_client(Trigger, '/teleop/arm')
        pause_cli = probe.create_client(Trigger, '/teleop/pause')

        ex = SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(probe)

        def spin_for(sec):
            t_end = time.monotonic() + sec
            while time.monotonic() < t_end:
                node._slave_rx_mono = time.monotonic()
                ex.spin_once(timeout_sec=0.005)

        def call_srv(cli):
            assert cli.wait_for_service(timeout_sec=1.0)
            fut = cli.call_async(Trigger.Request())
            t_end = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < t_end:
                node._slave_rx_mono = time.monotonic()
                ex.spin_once(timeout_sec=0.005)
            assert fut.done()
            return fut.result()

        spin_for(0.25)
        # 1. Starts safely DISARMED -> zero commands sent to Gazebo!
        assert node._mode == TeleopMode.DISARMED
        assert len(fwd_msgs) == 0

        # 2. Cannot arm while cal_valid == 0
        res_arm_fail = call_srv(arm_cli)
        assert not res_arm_fail.success and 'calibration' in res_arm_fail.message.lower()

        # 3. Calibrate HOME -> cal_valid becomes 1 -> arm succeeds
        res_cal = call_srv(cal_cli)
        assert res_cal.success and cal_received.is_set()
        spin_for(0.15)
        res_arm_ok = call_srv(arm_cli)
        assert res_arm_ok.success
        assert node._mode == TeleopMode.TELEOPERATION

        # 4. Stream 0.6 s -> ramp finishes & J2 reaches -30 deg (-0.5236 rad)
        spin_for(0.6)
        assert len(fwd_msgs) >= 25
        assert math.isclose(fwd_msgs[-1].data[1], -math.radians(30.0), abs_tol=0.03)

        # 5. Check Section 13 sync telemetry payload
        assert len(telem_msgs) >= 10
        t_last = json.loads(telem_msgs[-1].data)
        assert t_last['mode'] == 'TELEOPERATION'
        assert t_last['adc_scan_us'] == 1420
        assert t_last['sw_comm_latency_ms'] is not None and t_last['sw_comm_latency_ms'] < 30.0
        assert set(t_last['clocks'].keys()) == {'wall_time_ns', 'ros_time_ns', 'gazebo_sim_time_ns', 'esp32_local_us'}

        # 6. Comm loss triggers SIMULATION_ERROR automatically
        pause_tx.set()
        spin_for(0.35)
        assert node._mode == TeleopMode.SIMULATION_ERROR

        # 7. Pause service works cleanly
        res_pause = call_srv(pause_cli)
        assert res_pause.success and node._mode == TeleopMode.PAUSED
    finally:
        stop_emu.set()
        if node is not None:
            node.destroy_node()
        if probe is not None:
            probe.destroy_node()
        rclpy.shutdown()
        emu_thread.join(timeout=1.0)
        for fd in (master_fd, slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass
