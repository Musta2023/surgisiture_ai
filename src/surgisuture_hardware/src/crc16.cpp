#include "surgisuture_hardware/crc16.hpp"

namespace surgisuture::hardware
{

uint16_t compute_crc16_ccitt(const uint8_t * data, std::size_t length)
{
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8U;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1U);
      }
    }
  }
  return crc;
}

uint16_t compute_crc16_ccitt(const std::vector<uint8_t> & payload)
{
  return compute_crc16_ccitt(payload.data(), payload.size());
}

}  // namespace surgisuture::hardware
