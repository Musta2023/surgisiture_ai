"""Layer-B Master-Slave teleoperation orchestrator node for SURGISUTURE AI."""

from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, Int32
from surgisuture_interfaces.msg import HardwareStatus, JointFeedbackState

from surgisuture_teleop.motion_pipeline import AxisTeleopConfig, SingleAxisTeleopPipeline


class MasterSlaveTeleopNode(Node):
    """Maps ESP32 Master potentiometer readings to safe Slave servo commands at 50 Hz."""

    def __init__(self) -> None:
        super().__init__('master_slave_teleop_node')

        self.declare_parameter('joint_name', 'comm_test_gpio12')
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('master_timeout_ms', 500)
        self.declare_parameter('adc_min', 0)
        self.declare_parameter('adc_max', 4095)
        self.declare_parameter('rad_min', -1.57079632679)
        self.declare_parameter('rad_max', 1.57079632679)
        self.declare_parameter('rad_offset', 0.0)
        self.declare_parameter('inverted', False)
        self.declare_parameter('ema_alpha', 0.25)
        self.declare_parameter('deadband_rad', 0.015)
        self.declare_parameter('max_velocity_rad_s', 1.5)
        self.declare_parameter('max_acceleration_rad_s2', 4.0)

        self._joint_name = str(self.get_parameter('joint_name').value)
        rate_hz = max(1.0, min(100.0, float(self.get_parameter('control_rate_hz').value)))
        self._dt = 1.0 / rate_hz
        self._master_timeout_ns = int(self.get_parameter('master_timeout_ms').value) * 1_000_000

        cfg = AxisTeleopConfig(
            joint_name=self._joint_name,
            adc_min=int(self.get_parameter('adc_min').value),
            adc_max=int(self.get_parameter('adc_max').value),
            rad_min=float(self.get_parameter('rad_min').value),
            rad_max=float(self.get_parameter('rad_max').value),
            rad_offset=float(self.get_parameter('rad_offset').value),
            inverted=bool(self.get_parameter('inverted').value),
            ema_alpha=float(self.get_parameter('ema_alpha').value),
            deadband_rad=float(self.get_parameter('deadband_rad').value),
            max_velocity_rad_s=float(self.get_parameter('max_velocity_rad_s').value),
            max_acceleration_rad_s2=float(self.get_parameter('max_acceleration_rad_s2').value),
        )
        self._pipeline = SingleAxisTeleopPipeline(cfg)

        self._latest_adc: Optional[int] = None
        self._last_adc_time_ns: int = 0
        self._master_ready: bool = False

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._adc_sub = self.create_subscription(
            Int32, 'hardware/esp32_master/raw_adc', self._on_raw_adc, qos
        )
        self._master_status_sub = self.create_subscription(
            HardwareStatus, 'hardware/esp32_master/status', self._on_master_status, qos
        )
        self._target_pub = self.create_publisher(Float64, 'comm_test/target_angle', qos)
        self._feedback_pub = self.create_publisher(JointFeedbackState, 'teleop/joint_feedback', qos)
        self._timer = self.create_timer(self._dt, self._on_control_tick)

        self.get_logger().info(
            f'MasterSlaveTeleopNode started for {self._joint_name} at {rate_hz:.1f} Hz '
            '(waiting for Master ESP32 stream)'
        )

    def _on_raw_adc(self, msg: Int32) -> None:
        self._latest_adc = int(msg.data)
        self._last_adc_time_ns = self.get_clock().now().nanoseconds

    def _on_master_status(self, msg: HardwareStatus) -> None:
        self._master_ready = (
            msg.state == HardwareStatus.STATE_READY and not msg.watchdog_triggered
        )

    def _on_control_tick(self) -> None:
        now = self.get_clock().now()
        if self._latest_adc is None:
            return

        age_ns = now.nanoseconds - self._last_adc_time_ns
        if not self._master_ready or age_ns > self._master_timeout_ns:
            self._pipeline.hold()
            self.get_logger().warn(
                'Master ESP32 stream stale or not READY — holding last safe target',
                throttle_duration_sec=3.0,
            )
            return

        measured_rad, safe_cmd_rad = self._pipeline.step(self._latest_adc, self._dt)

        cmd_msg = Float64()
        cmd_msg.data = safe_cmd_rad
        self._target_pub.publish(cmd_msg)

        fb = JointFeedbackState()
        fb.header.stamp = now.to_msg()
        fb.joint_names = [self._joint_name]
        fb.master_measured_positions = [measured_rad]
        fb.follower_commanded_positions = [safe_cmd_rad]
        fb.follower_estimated_positions = []
        fb.follower_measured_positions = []  # MG996R has NO physical encoder feedback
        fb.has_master_feedback = True
        fb.has_follower_physical_feedback = False
        self._feedback_pub.publish(fb)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = MasterSlaveTeleopNode()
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
