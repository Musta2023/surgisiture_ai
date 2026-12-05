#include "surgisuture_hardware/protocol_codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <vector>

#include "surgisuture_hardware/crc16.hpp"

namespace surgisuture::hardware
{

namespace
{
std::vector<std::string> split_csv(const std::string & s)
{
  std::vector<std::string> tokens;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    tokens.push_back(item);
  }
  return tokens;
}

bool parse_u32(const std::string & s, uint32_t & out)
{
  if (s.empty()) {
    return false;
  }
  try {
    std::size_t idx = 0;
    const unsigned long val = std::stoul(s, &idx, 10);
    if (idx != s.size() || val > 0xFFFFFFFFUL) {
      return false;
    }
    out = static_cast<uint32_t>(val);
    return true;
  } catch (...) {
    return false;
  }
}
}  // namespace

std::string encode_slave_command(const SlaveCommandFrame & cmd)
{
  std::ostringstream body;
  body << "CMD,"
       << cmd.sequence_id << ','
       << (cmd.arm ? 1 : 0) << ','
       << static_cast<unsigned int>(cmd.channel) << ','
       << cmd.target_pwm_us;

  const std::string body_str = body.str();
  const uint16_t crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body_str.data()), body_str.size());

  std::ostringstream frame;
  frame << '$' << body_str << '*'
        << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << crc
        << '\n';
  return frame.str();
}

std::optional<SlaveAckFrame> decode_slave_ack(const std::string & raw_line)
{
  std::string line = raw_line;
  while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
    line.pop_back();
  }
  if (line.size() < 10 || line.front() != '$') {
    return std::nullopt;
  }

  const std::size_t star_pos = line.rfind('*');
  if (star_pos == std::string::npos || star_pos + 5 != line.size()) {
    return std::nullopt;
  }

  const std::string body = line.substr(1, star_pos - 1);
  const std::string crc_hex = line.substr(star_pos + 1, 4);

  uint16_t rx_crc = 0;
  try {
    std::size_t idx = 0;
    const unsigned long parsed = std::stoul(crc_hex, &idx, 16);
    if (idx != 4 || parsed > 0xFFFFUL) {
      return std::nullopt;
    }
    rx_crc = static_cast<uint16_t>(parsed);
  } catch (...) {
    return std::nullopt;
  }

  const uint16_t expected_crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body.data()), body.size());
  if (rx_crc != expected_crc) {
    return std::nullopt;
  }

  const auto fields = split_csv(body);
  if (fields.size() != 7 || fields[0] != "ACK") {
    return std::nullopt;
  }

  uint32_t seq = 0;
  uint32_t armed = 0;
  uint32_t wdg = 0;
  uint32_t est_us = 0;
  uint32_t crc_errs = 0;
  uint32_t status = 0;
  if (!parse_u32(fields[1], seq) ||
    !parse_u32(fields[2], armed) || (armed > 1U) ||
    !parse_u32(fields[3], wdg) || (wdg > 1U) ||
    !parse_u32(fields[4], est_us) || (est_us > 5000U) ||
    !parse_u32(fields[5], crc_errs) ||
    !parse_u32(fields[6], status) || (status > 255U))
  {
    return std::nullopt;
  }

  SlaveAckFrame ack;
  ack.sequence_id = seq;
  ack.armed = (armed == 1U);
  ack.watchdog_triggered = (wdg == 1U);
  ack.estimated_pwm_us = static_cast<uint16_t>(est_us);
  ack.crc_errors = crc_errs;
  ack.status_code = static_cast<uint8_t>(status);
  return ack;
}

std::string encode_master_sample(const MasterSampleFrame & sample)
{
  std::ostringstream body;
  body << "MST,"
       << sample.sequence_id << ','
       << static_cast<unsigned int>(sample.channel) << ','
       << sample.raw_adc;

  const std::string body_str = body.str();
  const uint16_t crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body_str.data()), body_str.size());

  std::ostringstream frame;
  frame << '$' << body_str << '*'
        << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << crc
        << '\n';
  return frame.str();
}

std::optional<MasterSampleFrame> decode_master_sample(const std::string & raw_line)
{
  std::string line = raw_line;
  while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
    line.pop_back();
  }
  if (line.size() < 10 || line.front() != '$') {
    return std::nullopt;
  }

  const std::size_t star_pos = line.rfind('*');
  if (star_pos == std::string::npos || star_pos + 5 != line.size()) {
    return std::nullopt;
  }

  const std::string body = line.substr(1, star_pos - 1);
  const std::string crc_hex = line.substr(star_pos + 1, 4);

  uint16_t rx_crc = 0;
  try {
    std::size_t idx = 0;
    const unsigned long parsed = std::stoul(crc_hex, &idx, 16);
    if (idx != 4 || parsed > 0xFFFFUL) {
      return std::nullopt;
    }
    rx_crc = static_cast<uint16_t>(parsed);
  } catch (...) {
    return std::nullopt;
  }

  const uint16_t expected_crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body.data()), body.size());
  if (rx_crc != expected_crc) {
    return std::nullopt;
  }

  const auto fields = split_csv(body);
  if (fields.size() != 4 || fields[0] != "MST") {
    return std::nullopt;
  }

  uint32_t seq = 0;
  uint32_t ch = 0;
  uint32_t adc = 0;
  if (!parse_u32(fields[1], seq) ||
    !parse_u32(fields[2], ch) || (ch > 15U) ||
    !parse_u32(fields[3], adc) || (adc > 4095U))
  {
    return std::nullopt;
  }

  MasterSampleFrame sample;
  sample.sequence_id = seq;
  sample.channel = static_cast<uint8_t>(ch);
  sample.raw_adc = static_cast<uint16_t>(adc);
  return sample;
}

uint16_t radians_to_pwm_us(
  double angle_rad,
  double rad_min,
  double rad_max,
  uint16_t pwm_min_us,
  uint16_t pwm_max_us,
  bool inverted)
{
  if (!std::isfinite(angle_rad) || rad_max <= rad_min || pwm_max_us <= pwm_min_us) {
    return static_cast<uint16_t>((static_cast<uint32_t>(pwm_min_us) + pwm_max_us) / 2U);
  }
  const double clamped = std::clamp(angle_rad, rad_min, rad_max);
  double ratio = (clamped - rad_min) / (rad_max - rad_min);
  if (inverted) {
    ratio = 1.0 - ratio;
  }
  const double us = static_cast<double>(pwm_min_us) +
    ratio * static_cast<double>(pwm_max_us - pwm_min_us);
  return static_cast<uint16_t>(std::lround(std::clamp(
    us, static_cast<double>(pwm_min_us), static_cast<double>(pwm_max_us))));
}

double pwm_us_to_radians(
  uint16_t pwm_us,
  double rad_min,
  double rad_max,
  uint16_t pwm_min_us,
  uint16_t pwm_max_us,
  bool inverted)
{
  if (rad_max <= rad_min || pwm_max_us <= pwm_min_us) {
    return 0.0;
  }
  const uint16_t clamped = std::clamp(pwm_us, pwm_min_us, pwm_max_us);
  double ratio = static_cast<double>(clamped - pwm_min_us) /
    static_cast<double>(pwm_max_us - pwm_min_us);
  if (inverted) {
    ratio = 1.0 - ratio;
  }
  return rad_min + ratio * (rad_max - rad_min);
}

}  // namespace surgisuture::hardware
