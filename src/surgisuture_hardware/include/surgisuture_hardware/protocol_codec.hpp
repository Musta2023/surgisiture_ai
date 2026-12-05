#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace surgisuture::hardware
{

/// Command frame from Jetson to ESP32 Slave (single or multi-channel extensible).
/// Wire format: $CMD,<seq>,<arm:0|1>,<channel>,<target_us>*<CRC16_HEX>\n
struct SlaveCommandFrame
{
  uint32_t sequence_id{0};
  bool arm{false};
  uint8_t channel{0};
  uint16_t target_pwm_us{1500};
};

/// Acknowledgement / telemetry frame from ESP32 Slave to Jetson.
/// Wire format: $ACK,<seq>,<armed:0|1>,<watchdog:0|1>,<est_us>,<crc_err_count>,<status_code>*<CRC16_HEX>\n
struct SlaveAckFrame
{
  uint32_t sequence_id{0};
  bool armed{false};
  bool watchdog_triggered{false};
  uint16_t estimated_pwm_us{1500};
  uint32_t crc_errors{0};
  uint8_t status_code{0};  // 0=OK, 1=DISARMED, 2=WATCHDOG_SAFE, 3=CLAMPED, 4=BAD_SEQ
};

/// Potentiometer sample frame from ESP32 Master to Jetson.
/// Wire format: $MST,<seq>,<channel>,<raw_adc>*<CRC16_HEX>\n
struct MasterSampleFrame
{
  uint32_t sequence_id{0};
  uint8_t channel{0};
  uint16_t raw_adc{0};  // 12-bit ESP32 ADC value [0..4095]
};

/// Encode a SlaveCommandFrame into a CRC16-CCITT authenticated ASCII line.
std::string encode_slave_command(const SlaveCommandFrame & cmd);

/// Decode and validate a SlaveAckFrame line (CRC16-CCITT + field validation).
std::optional<SlaveAckFrame> decode_slave_ack(const std::string & line);

/// Encode a MasterSampleFrame (useful for tests/HIL simulation).
std::string encode_master_sample(const MasterSampleFrame & sample);

/// Decode and validate a MasterSampleFrame line (CRC16-CCITT + range check).
std::optional<MasterSampleFrame> decode_master_sample(const std::string & line);

/// Convert target angle in radians to calibrated servo PWM microseconds (clamped).
uint16_t radians_to_pwm_us(
  double angle_rad,
  double rad_min,
  double rad_max,
  uint16_t pwm_min_us,
  uint16_t pwm_max_us,
  bool inverted);

/// Convert open-loop estimated PWM microseconds back to radians (never physical feedback).
double pwm_us_to_radians(
  uint16_t pwm_us,
  double rad_min,
  double rad_max,
  uint16_t pwm_min_us,
  uint16_t pwm_max_us,
  bool inverted);

}  // namespace surgisuture::hardware
