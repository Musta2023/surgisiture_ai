#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace surgisuture::hardware
{

/// Compute CRC16-CCITT (poly 0x1021, init 0xFFFF) for framed hardware packets.
uint16_t compute_crc16_ccitt(const uint8_t * data, std::size_t length);

/// Convenience overload for std::vector<uint8_t>.
uint16_t compute_crc16_ccitt(const std::vector<uint8_t> & payload);

}  // namespace surgisuture::hardware
