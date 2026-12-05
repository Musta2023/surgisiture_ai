#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "surgisuture_hardware/crc16.hpp"
#include "surgisuture_hardware/transport.hpp"

using surgisuture::hardware::MockTransport;
using surgisuture::hardware::compute_crc16_ccitt;

TEST(Crc16CcittTest, StandardCheckVector)
{
  // Standard CRC-16/CCITT-FALSE check value for ASCII "123456789" is 0x29B1.
  const std::vector<uint8_t> input = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(compute_crc16_ccitt(input), 0x29B1U);
}

TEST(Crc16CcittTest, DetectsSingleBitFlip)
{
  std::vector<uint8_t> payload = {0xAA, 0x55, 0x01, 0x10, 0x20};
  const uint16_t original = compute_crc16_ccitt(payload);
  payload[2] ^= 0x01U;
  EXPECT_NE(compute_crc16_ccitt(payload), original);
}

TEST(MockTransportTest, RejectsIoWhenClosedAndTransfersWhenOpen)
{
  MockTransport transport;
  const std::vector<uint8_t> out = {0x01, 0x02, 0x03};
  uint8_t in[4] = {0};

  EXPECT_FALSE(transport.is_open());
  EXPECT_EQ(transport.write(out.data(), out.size()), -1);
  EXPECT_EQ(transport.read(in, sizeof(in), 10), -1);

  ASSERT_TRUE(transport.open());
  EXPECT_EQ(transport.write(out.data(), out.size()), 3);
  EXPECT_EQ(transport.tx_history(), out);

  transport.inject_rx({0xDE, 0xAD});
  EXPECT_EQ(transport.read(in, sizeof(in), 10), 2);
  EXPECT_EQ(in[0], 0xDE);
  EXPECT_EQ(in[1], 0xAD);

  transport.close();
  EXPECT_FALSE(transport.is_open());
}
