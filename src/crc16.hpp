#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace telemetry {

// CRC-16/CCITT-FALSE parameters (specs/01-binary-protocol.md & ADR-001):
//   Polynomial : 0x1021 (x^16 + x^12 + x^5 + 1, normal/MSB-first form)
//   Initial    : 0xFFFF
//   RefIn/Out  : false / false
//   XorOut     : 0x0000
//   Check("123456789") == 0x29B1
inline constexpr uint16_t kCrc16Poly = 0x1021U;
inline constexpr uint16_t kCrc16Init = 0xFFFFU;

// Computes CRC-16/CCITT-FALSE over a contiguous byte view.
//
// Why `std::span<const std::byte>`?
// - It is just `{const std::byte* ptr, std::size_t size}` (16 bytes on 64-bit).
// - It borrows memory from an array, vector, or mmap buffer with ZERO copies
//   and ZERO heap allocations on the hot path.
//
// Marked `constexpr` so the compiler can even evaluate and verify known test
// vectors at compile time (e.g., via `static_assert`).
[[nodiscard]] constexpr uint16_t ComputeCrc16(
    std::span<const std::byte> data) noexcept {
  uint16_t crc = kCrc16Init;

  for (const std::byte raw_byte : data) {
    // Convert std::byte (an opaque byte type with no arithmetic) to uint8_t,
    // then XOR it into the top 8 bits of the 16-bit CRC register.
    const auto byte = std::to_integer<uint8_t>(raw_byte);
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(byte) << 8U));

    // Shift through all 8 bits MSB-first; whenever the outgoing top bit is 1,
    // XOR with the generator polynomial 0x1021.
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1U) ^ kCrc16Poly);
      } else {
        crc = static_cast<uint16_t>(crc << 1U);
      }
    }
  }

  return crc;
}

}  // namespace telemetry
