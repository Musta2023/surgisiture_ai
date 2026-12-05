#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "surgisuture_hardware/posix_serial_transport.hpp"
#include "surgisuture_hardware/protocol_codec.hpp"
#include "surgisuture_interfaces/msg/hardware_status.hpp"
#include "surgisuture_interfaces/msg/joint_feedback_state.hpp"
#include "surgisuture_interfaces/msg/safety_state.hpp"
#include "surgisuture_interfaces/srv/set_arm_state.hpp"
#include "surgisuture_interfaces/srv/trigger_e_stop.hpp"

namespace surgisuture::hardware
{

using HardwareStatus = surgisuture_interfaces::msg::HardwareStatus;
using JointFeedbackState = surgisuture_interfaces::msg::JointFeedbackState;
using SafetyState = surgisuture_interfaces::msg::SafetyState;
using SetArmState = surgisuture_interfaces::srv::SetArmState;
using TriggerEStop = surgisuture_interfaces::srv::TriggerEStop;

/// Isolated communication-test ROS 2 node for validating Jetson <-> ESP32 serial framing
/// on a single test servo (GPIO 12) while preserving SURGISUTURE AI Layer-C abstractions.
class Esp32CommTestBridge : public rclcpp::Node
{
public:
  Esp32CommTestBridge()
  : Node("esp32_comm_test_bridge")
  {
    port_path_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baud_rate_ = declare_parameter<int>("baud_rate", 115200);
    command_rate_hz_ = std::clamp(declare_parameter<double>("command_rate_hz", 20.0), 1.0, 50.0);
    watchdog_timeout_ms_ = declare_parameter<int>("watchdog_timeout_ms", 500);
    reconnect_interval_ms_ = declare_parameter<int>("reconnect_interval_ms", 1000);
    joint_name_ = declare_parameter<std::string>("joint_name", "comm_test_gpio12");
    channel_ = static_cast<uint8_t>(std::clamp<int64_t>(declare_parameter<int64_t>("channel", 0), 0, 15));
    rad_min_ = declare_parameter<double>("rad_min", -1.57079632679);
    rad_max_ = declare_parameter<double>("rad_max", 1.57079632679);
    max_velocity_rad_s_ = std::max(0.05, declare_parameter<double>("max_velocity_rad_s", 1.0));
    pwm_min_us_ = static_cast<uint16_t>(std::clamp<int64_t>(declare_parameter<int64_t>("pwm_min_us", 600), 500, 2500));
    pwm_max_us_ = static_cast<uint16_t>(std::clamp<int64_t>(declare_parameter<int64_t>("pwm_max_us", 2400), 500, 2500));
    inverted_ = declare_parameter<bool>("inverted", false);

    transport_ = std::make_unique<PosixSerialTransport>(port_path_, baud_rate_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    status_pub_ = create_publisher<HardwareStatus>("hardware/esp32_slave/status", qos);
    feedback_pub_ = create_publisher<JointFeedbackState>("hardware/joint_feedback", qos);

    target_sub_ = create_subscription<std_msgs::msg::Float64>(
      "comm_test/target_angle", qos,
      [this](const std_msgs::msg::Float64::SharedPtr msg) { on_target_angle(msg); });

    arm_srv_ = create_service<SetArmState>(
      "comm_test/set_arm_state",
      [this](const SetArmState::Request::SharedPtr req, SetArmState::Response::SharedPtr res) {
        on_set_arm_state(req, res);
      });

    estop_srv_ = create_service<TriggerEStop>(
      "comm_test/trigger_estop",
      [this](const TriggerEStop::Request::SharedPtr req, TriggerEStop::Response::SharedPtr res) {
        on_trigger_estop(req, res);
      });

    const auto period = std::chrono::duration<double>(1.0 / command_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      [this]() { on_control_tick(); });

    RCLCPP_INFO(
      get_logger(),
      "Esp32CommTestBridge ready on %s (rate=%.1f Hz, DISARMED by default). "
      "Call comm_test/set_arm_state with arm=true, operator_confirmed=true to arm.",
      transport_->endpoint_description().c_str(), command_rate_hz_);
  }

  ~Esp32CommTestBridge() override
  {
    send_safe_disarm_frame();
    if (transport_) {
      transport_->close();
    }
  }

private:
  void on_target_angle(const std_msgs::msg::Float64::SharedPtr msg)
  {
    if (!std::isfinite(msg->data)) {
      RCLCPP_WARN(get_logger(), "Rejected non-finite target_angle command");
      return;
    }
    requested_angle_rad_ = std::clamp(msg->data, rad_min_, rad_max_);
  }

  void on_set_arm_state(
    const SetArmState::Request::SharedPtr req,
    SetArmState::Response::SharedPtr res)
  {
    if (!req->arm) {
      armed_ = false;
      res->success = true;
      res->servos_armed = false;
      res->message = "Servo disarmed";
      RCLCPP_INFO(get_logger(), "Servo DISARMED by operator");
      return;
    }
    if (estop_active_) {
      res->success = false;
      res->servos_armed = false;
      res->message = "Cannot arm while software E-stop is active";
      return;
    }
    if (!req->operator_confirmed) {
      res->success = false;
      res->servos_armed = false;
      res->message = "Arming rejected: operator_confirmed must be true";
      return;
    }
    if (!transport_->is_open()) {
      res->success = false;
      res->servos_armed = false;
      res->message = "Cannot arm: ESP32 serial transport is disconnected";
      return;
    }
    armed_ = true;
    commanded_angle_rad_ = std::clamp(estimated_angle_rad_, rad_min_, rad_max_);
    requested_angle_rad_ = commanded_angle_rad_;
    res->success = true;
    res->servos_armed = true;
    res->message = "Servo ARMED (communication test mode)";
    RCLCPP_WARN(get_logger(), "Servo ARMED by operator on channel %u", channel_);
  }

  void on_trigger_estop(
    const TriggerEStop::Request::SharedPtr req,
    TriggerEStop::Response::SharedPtr res)
  {
    if (req->engage) {
      estop_active_ = true;
      armed_ = false;
      send_safe_disarm_frame();
      res->success = true;
      res->current_mode = SafetyState::MODE_ESTOP;
      res->message = "Software E-stop ENGAGED: " + req->reason;
      RCLCPP_ERROR(get_logger(), "Software E-stop ENGAGED: %s", req->reason.c_str());
    } else {
      estop_active_ = false;
      armed_ = false;
      res->success = true;
      res->current_mode = SafetyState::MODE_DISARMED;
      res->message = "Software E-stop released (system remains DISARMED)";
      RCLCPP_INFO(get_logger(), "Software E-stop released; system remains DISARMED");
    }
  }

  void send_safe_disarm_frame()
  {
    if (!transport_ || !transport_->is_open()) {
      return;
    }
    SlaveCommandFrame cmd;
    cmd.sequence_id = ++sequence_id_;
    cmd.arm = false;
    cmd.channel = channel_;
    cmd.target_pwm_us = radians_to_pwm_us(
      commanded_angle_rad_, rad_min_, rad_max_, pwm_min_us_, pwm_max_us_, inverted_);
    const std::string wire = encode_slave_command(cmd);
    (void)transport_->write(reinterpret_cast<const uint8_t *>(wire.data()), wire.size());
  }

  void try_reconnect(const std::chrono::steady_clock::time_point now)
  {
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now - last_reconnect_attempt_).count();
    if (elapsed_ms < reconnect_interval_ms_) {
      return;
    }
    last_reconnect_attempt_ = now;
    if (transport_->open()) {
      rx_buffer_.clear();
      last_valid_ack_time_ = now;
      RCLCPP_INFO(get_logger(), "Connected to %s", transport_->endpoint_description().c_str());
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Waiting for ESP32 on %s (%s)",
        port_path_.c_str(), transport_->last_error().c_str());
    }
  }

  void on_control_tick()
  {
    const auto now_steady = std::chrono::steady_clock::now();
    const double dt = 1.0 / command_rate_hz_;

    if (!transport_->is_open()) {
      armed_ = false;
      try_reconnect(now_steady);
      publish_telemetry(now_steady, false, "Serial port disconnected");
      return;
    }

    // Apply rate limiting toward requested angle while armed.
    if (armed_ && !estop_active_) {
      const double max_delta = max_velocity_rad_s_ * dt;
      const double delta = std::clamp(
        requested_angle_rad_ - commanded_angle_rad_, -max_delta, max_delta);
      commanded_angle_rad_ = std::clamp(commanded_angle_rad_ + delta, rad_min_, rad_max_);
    }

    SlaveCommandFrame cmd;
    cmd.sequence_id = ++sequence_id_;
    cmd.arm = (armed_ && !estop_active_);
    cmd.channel = channel_;
    cmd.target_pwm_us = radians_to_pwm_us(
      commanded_angle_rad_, rad_min_, rad_max_, pwm_min_us_, pwm_max_us_, inverted_);

    const std::string wire = encode_slave_command(cmd);
    const auto tx_time = std::chrono::steady_clock::now();
    const auto written = transport_->write(
      reinterpret_cast<const uint8_t *>(wire.data()), wire.size());
    if (written < 0) {
      RCLCPP_ERROR(get_logger(), "Serial write error: %s", transport_->last_error().c_str());
      armed_ = false;
      transport_->close();
      publish_telemetry(now_steady, false, "Serial write failure");
      return;
    }

    // Read available ACK bytes (short non-blocking poll to avoid starving ROS executor).
    uint8_t chunk[256];
    const auto n = transport_->read(chunk, sizeof(chunk), 15);
    if (n < 0) {
      RCLCPP_ERROR(get_logger(), "Serial read error: %s", transport_->last_error().c_str());
      armed_ = false;
      transport_->close();
      publish_telemetry(now_steady, false, "Serial read failure");
      return;
    }
    if (n > 0) {
      rx_buffer_.append(reinterpret_cast<const char *>(chunk), static_cast<std::size_t>(n));
    }

    bool got_ack = false;
    std::size_t nl_pos = std::string::npos;
    while ((nl_pos = rx_buffer_.find('\n')) != std::string::npos) {
      const std::string line = rx_buffer_.substr(0, nl_pos);
      rx_buffer_.erase(0, nl_pos + 1);
      if (line.empty()) {
        continue;
      }
      const auto ack = decode_slave_ack(line);
      if (!ack.has_value()) {
        ++local_crc_errors_;
        continue;
      }
      got_ack = true;
      last_valid_ack_time_ = std::chrono::steady_clock::now();
      last_ack_ = *ack;
      last_rtt_ms_ = static_cast<float>(
        std::chrono::duration<double, std::milli>(last_valid_ack_time_ - tx_time).count());
      estimated_angle_rad_ = pwm_us_to_radians(
        ack->estimated_pwm_us, rad_min_, rad_max_, pwm_min_us_, pwm_max_us_, inverted_);
    }

    if (rx_buffer_.size() > 1024) {
      rx_buffer_.clear();
    }

    const auto since_ack_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - last_valid_ack_time_).count();
    const bool comm_healthy = (since_ack_ms <= watchdog_timeout_ms_);
    if (!comm_healthy && armed_) {
      RCLCPP_ERROR(get_logger(), "ESP32 ACK timeout (%ld ms) - disarming", since_ack_ms);
      armed_ = false;
    }

    std::string note = comm_healthy ? (got_ack ? "ACK OK" : "Connected") : "ACK watchdog timeout";
    publish_telemetry(now_steady, comm_healthy, note);
  }

  void publish_telemetry(
    const std::chrono::steady_clock::time_point /*now_steady*/,
    bool comm_healthy,
    const std::string & status_text)
  {
    const auto stamp = get_clock()->now();

    HardwareStatus hw;
    hw.header.stamp = stamp;
    hw.device_id = "esp32_slave_comm_test";
    hw.role = HardwareStatus::ROLE_SLAVE;
    if (estop_active_) {
      hw.state = HardwareStatus::STATE_ESTOP;
    } else if (!transport_->is_open()) {
      hw.state = HardwareStatus::STATE_DISCONNECTED;
    } else if (!comm_healthy || last_ack_.watchdog_triggered) {
      hw.state = HardwareStatus::STATE_FAULT;
    } else {
      hw.state = HardwareStatus::STATE_READY;
    }
    hw.servos_armed = armed_ && last_ack_.armed;
    hw.watchdog_triggered = !comm_healthy || last_ack_.watchdog_triggered;
    hw.last_sequence_id = last_ack_.sequence_id;
    hw.dropped_frames = (sequence_id_ > last_ack_.sequence_id) ?
      (sequence_id_ - last_ack_.sequence_id) : 0U;
    hw.crc_errors = local_crc_errors_ + last_ack_.crc_errors;
    hw.round_trip_ms = last_rtt_ms_;
    hw.update_rate_hz = static_cast<float>(command_rate_hz_);
    hw.status_message = status_text;
    status_pub_->publish(hw);

    JointFeedbackState fb;
    fb.header.stamp = stamp;
    fb.joint_names = {joint_name_};
    fb.master_measured_positions = {};
    fb.follower_commanded_positions = {commanded_angle_rad_};
    fb.follower_estimated_positions = {estimated_angle_rad_};
    fb.follower_measured_positions = {};  // MG996R has NO physical feedback
    fb.has_master_feedback = false;
    fb.has_follower_physical_feedback = false;
    feedback_pub_->publish(fb);
  }

  std::string port_path_;
  int baud_rate_{115200};
  double command_rate_hz_{20.0};
  int watchdog_timeout_ms_{500};
  int reconnect_interval_ms_{1000};
  std::string joint_name_;
  uint8_t channel_{0};
  double rad_min_{-1.57079632679};
  double rad_max_{1.57079632679};
  double max_velocity_rad_s_{1.0};
  uint16_t pwm_min_us_{600};
  uint16_t pwm_max_us_{2400};
  bool inverted_{false};

  std::unique_ptr<PosixSerialTransport> transport_;
  std::string rx_buffer_;

  bool armed_{false};
  bool estop_active_{false};
  uint32_t sequence_id_{0};
  uint32_t local_crc_errors_{0};
  float last_rtt_ms_{0.0F};
  double requested_angle_rad_{0.0};
  double commanded_angle_rad_{0.0};
  double estimated_angle_rad_{0.0};
  SlaveAckFrame last_ack_{};
  std::chrono::steady_clock::time_point last_reconnect_attempt_{};
  std::chrono::steady_clock::time_point last_valid_ack_time_{};

  rclcpp::Publisher<HardwareStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<JointFeedbackState>::SharedPtr feedback_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::Service<SetArmState>::SharedPtr arm_srv_;
  rclcpp::Service<TriggerEStop>::SharedPtr estop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace surgisuture::hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<surgisuture::hardware::Esp32CommTestBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
