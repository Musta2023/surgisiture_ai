"""System health and Jetson resource diagnostics node for SURGISUTURE AI."""

from dataclasses import dataclass
import glob
import os
import shutil
import socket
from typing import Dict, List, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from surgisuture_interfaces.msg import SafetyState


@dataclass(frozen=True)
class HostMetrics:
    mem_total_mib: float
    mem_available_mib: float
    swap_total_mib: float
    disk_free_gib: float
    disk_used_pct: float
    load_avg_1m: float
    cpu_count: int
    max_temp_c: Optional[float]
    thermal_readings_c: Dict[str, float]


@dataclass(frozen=True)
class HealthThresholds:
    min_available_mem_warn_mib: float = 1024.0
    min_available_mem_error_mib: float = 512.0
    min_disk_free_warn_gib: float = 10.0
    max_temp_warn_c: float = 75.0
    max_temp_error_c: float = 85.0


def parse_meminfo(text: str) -> Tuple[float, float, float]:
    """Parse /proc/meminfo text into (total_mib, available_mib, swap_total_mib)."""
    values_kib: Dict[str, float] = {}
    for line in text.splitlines():
        parts = line.split(':')
        if len(parts) != 2:
            continue
        key = parts[0].strip()
        tokens = parts[1].strip().split()
        if tokens and tokens[0].isdigit():
            values_kib[key] = float(tokens[0])
    total_mib = values_kib.get('MemTotal', 0.0) / 1024.0
    avail_mib = values_kib.get('MemAvailable', 0.0) / 1024.0
    swap_mib = values_kib.get('SwapTotal', 0.0) / 1024.0
    return total_mib, avail_mib, swap_mib


def read_thermal_zones() -> Dict[str, float]:
    """Read Linux thermal zones in degrees Celsius (best-effort)."""
    readings: Dict[str, float] = {}
    for zone_dir in sorted(glob.glob('/sys/class/thermal/thermal_zone*')):
        type_path = os.path.join(zone_dir, 'type')
        temp_path = os.path.join(zone_dir, 'temp')
        try:
            with open(type_path, 'r', encoding='utf-8') as f:
                ztype = f.read().strip()
            with open(temp_path, 'r', encoding='utf-8') as f:
                raw_temp = float(f.read().strip())
            temp_c = raw_temp / 1000.0 if raw_temp > 200.0 else raw_temp
            if -40.0 < temp_c < 150.0:
                readings[ztype] = round(temp_c, 1)
        except (OSError, ValueError):
            continue
    return readings


def collect_host_metrics(disk_path: str = '/') -> HostMetrics:
    """Collect real Linux/Jetson host resource metrics without external dependencies."""
    with open('/proc/meminfo', 'r', encoding='utf-8') as f:
        mem_total_mib, mem_available_mib, swap_total_mib = parse_meminfo(f.read())

    disk = shutil.disk_usage(disk_path)
    disk_free_gib = disk.free / (1024.0 ** 3)
    disk_used_pct = (disk.used / disk.total) * 100.0 if disk.total > 0 else 0.0

    load_1m = os.getloadavg()[0] if hasattr(os, 'getloadavg') else 0.0
    cpu_count = os.cpu_count() or 1
    thermal = read_thermal_zones()
    max_temp = max(thermal.values()) if thermal else None

    return HostMetrics(
        mem_total_mib=round(mem_total_mib, 1),
        mem_available_mib=round(mem_available_mib, 1),
        swap_total_mib=round(swap_total_mib, 1),
        disk_free_gib=round(disk_free_gib, 2),
        disk_used_pct=round(disk_used_pct, 1),
        load_avg_1m=round(load_1m, 2),
        cpu_count=cpu_count,
        max_temp_c=max_temp,
        thermal_readings_c=thermal,
    )


def evaluate_host_health(
    metrics: HostMetrics,
    thresholds: HealthThresholds,
) -> Tuple[bytes, str]:
    """Evaluate host metrics against safety thresholds and return (level, summary)."""
    errors: List[str] = []
    warnings: List[str] = []

    if metrics.mem_available_mib < thresholds.min_available_mem_error_mib:
        errors.append(f'critical low RAM ({metrics.mem_available_mib:.0f} MiB free)')
    elif metrics.mem_available_mib < thresholds.min_available_mem_warn_mib:
        warnings.append(f'low RAM ({metrics.mem_available_mib:.0f} MiB free)')

    if metrics.disk_free_gib < thresholds.min_disk_free_warn_gib:
        warnings.append(f'low disk ({metrics.disk_free_gib:.1f} GiB free)')

    if metrics.max_temp_c is not None:
        if metrics.max_temp_c >= thresholds.max_temp_error_c:
            errors.append(f'over-temperature ({metrics.max_temp_c:.1f} C)')
        elif metrics.max_temp_c >= thresholds.max_temp_warn_c:
            warnings.append(f'high temperature ({metrics.max_temp_c:.1f} C)')

    if errors:
        return DiagnosticStatus.ERROR, '; '.join(errors + warnings)
    if warnings:
        return DiagnosticStatus.WARN, '; '.join(warnings)
    return DiagnosticStatus.OK, 'Host resources within nominal bounds'


class SystemDiagnosticsNode(Node):
    """Publishes Jetson host diagnostics and initial disarmed safety heartbeat."""

    def __init__(self) -> None:
        super().__init__('system_diagnostics_node')

        self.declare_parameter('publish_rate_hz', 1.0)
        self.declare_parameter('disk_path', '/')
        self.declare_parameter('min_available_mem_warn_mib', 1024.0)
        self.declare_parameter('min_available_mem_error_mib', 512.0)
        self.declare_parameter('min_disk_free_warn_gib', 10.0)
        self.declare_parameter('max_temp_warn_c', 75.0)
        self.declare_parameter('max_temp_error_c', 85.0)

        rate_hz = max(0.2, float(self.get_parameter('publish_rate_hz').value))
        self._disk_path = str(self.get_parameter('disk_path').value)
        self._thresholds = HealthThresholds(
            min_available_mem_warn_mib=float(
                self.get_parameter('min_available_mem_warn_mib').value
            ),
            min_available_mem_error_mib=float(
                self.get_parameter('min_available_mem_error_mib').value
            ),
            min_disk_free_warn_gib=float(
                self.get_parameter('min_disk_free_warn_gib').value
            ),
            max_temp_warn_c=float(self.get_parameter('max_temp_warn_c').value),
            max_temp_error_c=float(self.get_parameter('max_temp_error_c').value),
        )
        self._hostname = socket.gethostname()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', qos)
        self._safety_pub = self.create_publisher(SafetyState, 'safety/heartbeat', qos)
        self._timer = self.create_timer(1.0 / rate_hz, self._on_timer)

        self.get_logger().info(
            f'SystemDiagnosticsNode started on host={self._hostname} at {rate_hz:.2f} Hz'
        )

    def _on_timer(self) -> None:
        now = self.get_clock().now().to_msg()
        metrics = collect_host_metrics(self._disk_path)
        level, summary = evaluate_host_health(metrics, self._thresholds)

        status = DiagnosticStatus()
        status.level = level
        status.name = 'surgisuture_host: jetson_resources'
        status.hardware_id = self._hostname
        status.message = summary
        status.values = [
            KeyValue(key='mem_total_mib', value=str(metrics.mem_total_mib)),
            KeyValue(key='mem_available_mib', value=str(metrics.mem_available_mib)),
            KeyValue(key='swap_total_mib', value=str(metrics.swap_total_mib)),
            KeyValue(key='disk_free_gib', value=str(metrics.disk_free_gib)),
            KeyValue(key='disk_used_pct', value=str(metrics.disk_used_pct)),
            KeyValue(key='load_avg_1m', value=str(metrics.load_avg_1m)),
            KeyValue(key='cpu_count', value=str(metrics.cpu_count)),
            KeyValue(
                key='max_temp_c',
                value=str(metrics.max_temp_c) if metrics.max_temp_c is not None else 'N/A',
            ),
        ]

        diag_msg = DiagnosticArray()
        diag_msg.header.stamp = now
        diag_msg.status.append(status)
        self._diag_pub.publish(diag_msg)

        # Milestone 1 baseline heartbeat: system always starts DISARMED and non-moving.
        safety = SafetyState()
        safety.header.stamp = now
        safety.mode = SafetyState.MODE_DISARMED
        safety.software_estop_active = False
        safety.hardware_estop_active = False
        safety.motion_permitted = False
        safety.calibration_valid = False
        safety.active_faults = []
        self._safety_pub.publish(safety)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = SystemDiagnosticsNode()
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
