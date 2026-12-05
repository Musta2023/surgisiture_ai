#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "surgisuture_hardware/posix_serial_transport.hpp"
#include "surgisuture_hardware/protocol_codec.hpp"
#include "surgisuture_interfaces/msg/hardware_status.hpp"

namespace surgisuture::hardware
{

using HardwareStatus = surgisuture_interfaces::msg::HardwareStatus;

/// Layer-C ROS 2 driver for ESP32 Master (reads framed CRC16 potentiometer ADC samples).
/// Publishes raw ADC values and Master hardware health without coupling to Slave logic.
class Esp32MasterBridge : public rclcpp::Node
{
public:
  Esp32MasterBridge()
  : Node("esp32_master_bridge")
  {
    port_path_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baud_rate_ = static_cast<int>(declare_parameter<int64_t>("baud_rate", 115200));
    expected_channel_ = static_cast<uint8_t>(
      std::clamp<int64_t>(declare_parameter<int64_t>("channel", 0), 0, 15));
    poll_rate_hz_ = std::clamp(declare_parameter<double>("poll_rate_hz", 100.0), 10.0, 200.0);
    watchdog_timeout_ms_ = static_cast<int>(
      declare_parameter<int64_t>("watchdog_timeout_ms", 500));
    reconnect_interval_ms_ = static_cast<int>(
      declare_parameter<int64_t>("reconnect_interval_ms", 1000));

    transport_ = std::make_unique<PosixSerialTransport>(port_path_, baud_rate_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    raw_adc_pub_ = create_publisher<std_msgs::msg::Int32>("hardware/esp32_master/raw_adc", qos);
    status_pub_ = create_publisher<HardwareStatus>("hardware/esp32_master/status", qos);

    const auto poll_period_ms = std::max<int64_t>(
      5, static_cast<int64_t>(1000.0 / poll_rate_hz_));
    poll_timer_ = create_wall_timer(
      std::chrono::milliseconds(poll_period_ms),
      [this]() { on_poll(); });

    status_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),  // 10 Hz health status
      [this]() { publish_status(); });

    RCLCPP_INFO(
      get_logger(),
      "Esp32MasterBridge ready on %s (channel=%u, watchdog=%d ms)",
      transport_->endpoint_description().c_str(),
      static_cast<unsigned int>(expected_channel_),
      watchdog_timeout_ms_);
  }

  ~Esp32MasterBridge() override
  {
    if (transport_) {
      transport_->close();
    }
  }

private:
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
      has_received_frame_ = false;
      last_valid_rx_time_ = now;
      RCLCPP_INFO(get_logger(), "Connected to Master %s", transport_->endpoint_description().c_str());
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Waiting for ESP32 Master on %s (%s)",
        port_path_.c_str(), transport_->last_error().c_str());
    }
  }

  void on_poll()
  {
    const auto now = std::chrono::steady_clock::now();
    if (!transport_->is_open()) {
      try_reconnect(now);
      return;
    }

    uint8_t chunk[256];
    const auto n = transport_->read(chunk, sizeof(chunk), 2);
    if (n < 0) {
      RCLCPP_ERROR(get_logger(), "Master serial read error: %s", transport_->last_error().c_str());
      transport_->close();
      return;
    }
    if (n == 0) {
      return;
    }

    rx_buffer_.append(reinterpret_cast<const char *>(chunk), static_cast<std::size_t>(n));
    if (rx_buffer_.size() > 2048) {
      rx_buffer_.clear();
      ++crc_errors_;
      return;
    }

    std::size_t nl_pos = std::string::npos;
    while ((nl_pos = rx_buffer_.find('\n')) != std::string::npos) {
      const std::string line = rx_buffer_.substr(0, nl_pos);
      rx_buffer_.erase(0, nl_pos + 1);
      if (line.empty()) {
        continue;
      }

      const auto sample = decode_master_sample(line);
      if (!sample.has_value()) {
        ++crc_errors_;
        continue;
      }
      if (sample->channel != expected_channel_) {
        continue;
      }

      const auto rx_now = std::chrono::steady_clock::now();
      if (has_received_frame_) {
        if (sample->sequence_id > last_sequence_id_ + 1U) {
          dropped_frames_ += (sample->sequence_id - last_sequence_id_ - 1U);
        }
        const double dt_s = std::chrono::duration<double>(rx_now - last_valid_rx_time_).count();
        if (dt_s > 1e-4) {
          const float inst_hz = static_cast<float>(1.0 / dt_s);
          measured_rate_hz_ = (measured_rate_hz_ <= 0.0F) ?
            inst_hz : (0.85F * measured_rate_hz_ + 0.15F * inst_hz);
        }
      }

      has_received_frame_ = true;
      last_sequence_id_ = sample->sequence_id;
      last_valid_rx_time_ = rx_now;

      std_msgs::msg::Int32 adc_msg;
      adc_msg.data = static_cast<int32_t>(sample->raw_adc);
      raw_adc_pub_->publish(adc_msg);
    }
  }

  void publish_status()
  {
    const auto now = std::chrono::steady_clock::now();
    HardwareStatus hw;
    hw.header.stamp = get_clock()->now();
    hw.device_id = "esp32_master_gpio25";
    hw.role = HardwareStatus::ROLE_MASTER;
    hw.servos_armed = false;  // Master has potentiometers only, no actuators
    hw.last_sequence_id = last_sequence_id_;
    hw.dropped_frames = dropped_frames_;
    hw.crc_errors = crc_errors_;
    hw.round_trip_ms = 0.0F;
    hw.update_rate_hz = measured_rate_hz_;

    if (!transport_->is_open()) {
      hw.state = HardwareStatus::STATE_DISCONNECTED;
      hw.watchdog_triggered = true;
      hw.status_message = "Master serial port disconnected";
    } else {
      const auto since_rx_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_valid_rx_time_).count();
      if (!has_received_frame_ || since_rx_ms > watchdog_timeout_ms_) {
        hw.state = HardwareStatus::STATE_FAULT;
        hw.watchdog_triggered = true;
        hw.status_message = has_received_frame_ ?
          "Master frame watchdog timeout" : "Waiting for first valid $MST frame";
      } else {
        hw.state = HardwareStatus::STATE_READY;
        hw.watchdog_triggered = false;
        hw.status_message = "Master stream OK";
      }
    }

    status_pub_->publish(hw);
  }

  std::string port_path_;
  int baud_rate_{115200};
  uint8_t expected_channel_{0};
  double poll_rate_hz_{100.0};
  int watchdog_timeout_ms_{500};
  int reconnect_interval_ms_{1000};

  std::unique_ptr<PosixSerialTransport> transport_;
  std::string rx_buffer_;
  bool has_received_frame_{false};
  uint32_t last_sequence_id_{0};
  uint32_t dropped_frames_{0};
  uint32_t crc_errors_{0};
  float measured_rate_hz_{0.0F};
  std::chrono::steady_clock::time_point last_reconnect_attempt_{};
  std::chrono::steady_clock::time_point last_valid_rx_time_{};

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr raw_adc_pub_;
  rclcpp::Publisher<HardwareStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace surgisuture::hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<surgisuture::hardware::Esp32MasterBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
