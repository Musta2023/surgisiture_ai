#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>

#include "surgisuture_hardware/crc16.hpp"
#include "surgisuture_hardware/protocol_codec.hpp"

using surgisuture::hardware::SlaveCommandFrame;
using surgisuture::hardware::compute_crc16_ccitt;
using surgisuture::hardware::decode_slave_ack;
using surgisuture::hardware::encode_slave_command;
using surgisuture::hardware::pwm_us_to_radians;
using surgisuture::hardware::radians_to_pwm_us;

namespace
{
std::string make_valid_ack_line(const std::string & body)
{
  const uint16_t crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body.data()), body.size());
  std::ostringstream oss;
  oss << '$' << body << '*'
      << std::uppercase << std::hex << std::setw(4) << std::setfill('0') << crc
      << '\n';
  return oss.str();
}
}  // namespace

TEST(ProtocolCodecTest, EncodesDeterministicCommandFrame)
{
  SlaveCommandFrame cmd;
  cmd.sequence_id = 42;
  cmd.arm = true;
  cmd.channel = 0;
  cmd.target_pwm_us = 1500;

  const std::string encoded = encode_slave_command(cmd);
  ASSERT_EQ(encoded.front(), '$');
  ASSERT_EQ(encoded.back(), '\n');
  EXPECT_NE(encoded.find("$CMD,42,1,0,1500*"), std::string::npos);
}

TEST(ProtocolCodecTest, DecodesValidAckAndRejectsCorruptedCrc)
{
  const std::string valid = make_valid_ack_line("ACK,42,1,0,1520,0,0");
  const auto decoded = decode_slave_ack(valid);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->sequence_id, 42U);
  EXPECT_TRUE(decoded->armed);
  EXPECT_FALSE(decoded->watchdog_triggered);
  EXPECT_EQ(decoded->estimated_pwm_us, 1520U);
  EXPECT_EQ(decoded->crc_errors, 0U);
  EXPECT_EQ(decoded->status_code, 0U);

  std::string corrupted = valid;
  corrupted[6] = '9';  // mutate payload without updating CRC
  EXPECT_FALSE(decode_slave_ack(corrupted).has_value());
}

TEST(ProtocolCodecTest, MapsRadiansAndPwmSymmetricallyWithClamping)
{
  const double rmin = -1.57079632679;
  const double rmax = 1.57079632679;
  EXPECT_EQ(radians_to_pwm_us(0.0, rmin, rmax, 500, 2500, false), 1500U);
  EXPECT_EQ(radians_to_pwm_us(-99.0, rmin, rmax, 500, 2500, false), 500U);
  EXPECT_EQ(radians_to_pwm_us(99.0, rmin, rmax, 500, 2500, false), 2500U);
  EXPECT_EQ(radians_to_pwm_us(rmin, rmin, rmax, 500, 2500, true), 2500U);

  EXPECT_NEAR(pwm_us_to_radians(1500, rmin, rmax, 500, 2500, false), 0.0, 1e-6);
  EXPECT_NEAR(pwm_us_to_radians(2500, rmin, rmax, 500, 2500, true), rmin, 1e-6);
}

TEST(ProtocolCodecTest, EncodesAndDecodesMasterSampleWithValidation)
{
  surgisuture::hardware::MasterSampleFrame sample;
  sample.sequence_id = 101;
  sample.channel = 0;
  sample.raw_adc = 2048;

  const std::string wire = surgisuture::hardware::encode_master_sample(sample);
  const auto decoded = surgisuture::hardware::decode_master_sample(wire);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->sequence_id, 101U);
  EXPECT_EQ(decoded->channel, 0U);
  EXPECT_EQ(decoded->raw_adc, 2048U);

  // Reject out-of-range 12-bit ADC (>4095) even with valid CRC
  const std::string bad_adc = make_valid_ack_line("MST,102,0,5000");
  EXPECT_FALSE(surgisuture::hardware::decode_master_sample(bad_adc).has_value());

  // Reject corrupted CRC
  std::string bad_crc = wire;
  bad_crc[5] = '9';
  EXPECT_FALSE(surgisuture::hardware::decode_master_sample(bad_crc).has_value());
}
