#include "src/frame_parser.hpp"

#include <algorithm>

#include "src/crc16.hpp"

namespace telemetry {
namespace {

// Explicit little-endian decoding via byte shifts.
//
// Why NOT `reinterpret_cast<const uint16_t*>(&buffer[offset])`?
// 1. Unaligned pointer dereference is Undefined Behavior (UB) in C++.
// 2. Direct memory casts break if the host CPU is big-endian.
// Byte shifting is 100% portable, alignment-safe, and compiles down to a
// single load instruction on x86/ARM64.
[[nodiscard]] constexpr uint16_t ReadUint16Le(
    std::span<const std::byte> buf, std::size_t offset) noexcept {
  const auto b0 = std::to_integer<uint16_t>(buf[offset]);
  const auto b1 = std::to_integer<uint16_t>(buf[offset + 1]);
  return static_cast<uint16_t>(b0 | (b1 << 8U));
}

[[nodiscard]] constexpr uint64_t ReadUint64Le(
    std::span<const std::byte> buf, std::size_t offset) noexcept {
  uint64_t value = 0;
  for (std::size_t i = 0; i < 8; ++i) {
    value |= std::to_integer<uint64_t>(buf[offset + i]) << (i * 8U);
  }
  return value;
}

}  // namespace

ParseResult ParseFrame(std::span<const std::byte> buffer) noexcept {
  ParseResult result{};

  // 1. Must have at least the 14-byte header + 2-byte CRC trailer.
  if (buffer.size() < kHeaderBytes + kCrcBytes) {
    result.error = ParseError::kTruncatedHeader;
    return result;
  }

  // 2. Check magic sync word at offset 0 (0x55, 0xAA in little-endian = 0xAA55).
  const uint16_t sync = ReadUint16Le(buffer, 0);
  if (sync != kSyncWord) {
    result.error = ParseError::kInvalidSync;
    return result;
  }

  // 3. Validate payload length at offset 12 before using it to slice memory.
  const uint16_t payload_len = ReadUint16Le(buffer, 12);
  if (payload_len == 0 || payload_len > kMaxPayloadBytes) {
    result.error = ParseError::kInvalidPayloadLength;
    return result;
  }

  // 4. Ensure the entire declared frame (header + payload + CRC) is present.
  const std::size_t crc_offset = kHeaderBytes + payload_len;
  const std::size_t total_len = crc_offset + kCrcBytes;
  if (buffer.size() < total_len) {
    result.error = ParseError::kTruncatedFrame;
    return result;
  }

  // 5. Verify CRC-16-CCITT over [0 .. kHeaderBytes + payload_len - 1].
  const uint16_t computed_crc = ComputeCrc16(buffer.subspan(0, crc_offset));
  const uint16_t wire_crc = ReadUint16Le(buffer, crc_offset);
  if (computed_crc != wire_crc) {
    result.error = ParseError::kCrcMismatch;
    return result;
  }

  // 6. Populate fixed-size RawFrame (zero heap allocations).
  result.error = ParseError::kNone;
  result.bytes_consumed = total_len;
  result.frame.timestamp_us = ReadUint64Le(buffer, 2);
  result.frame.sensor_id = ReadUint16Le(buffer, 10);
  result.frame.payload_len = payload_len;

  const auto payload_view = buffer.subspan(kHeaderBytes, payload_len);
  std::copy(payload_view.begin(), payload_view.end(),
            result.frame.payload.begin());

  return result;
}

}  // namespace telemetry
