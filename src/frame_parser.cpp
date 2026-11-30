#include "src/frame_parser.hpp"

#include <algorithm>
#include <cstdint>

#include "frame_router/crc.hpp"

namespace telemetry {

namespace {

constexpr uint16_t ReadU16LE(std::span<const std::byte> buf, std::size_t offset) noexcept {
  const auto b0 = std::to_integer<uint16_t>(buf[offset]);
  const auto b1 = std::to_integer<uint16_t>(buf[offset + 1]);
  return static_cast<uint16_t>(b0 | (b1 << 8));
}

constexpr uint64_t ReadU64LE(std::span<const std::byte> buf, std::size_t offset) noexcept {
  uint64_t value = 0;
  for (std::size_t i = 0; i < 8; ++i) {
    value |= static_cast<uint64_t>(std::to_integer<uint8_t>(buf[offset + i])) << (i * 8);
  }
  return value;
}

}  // namespace

ParseResult ParseFrame(std::span<const std::byte> buffer) noexcept {
  ParseResult result{};

  if (buffer.size() < kHeaderBytes + kCrcBytes) {
    result.error = ParseError::kTruncatedHeader;
    return result;
  }

  const uint16_t sync = ReadU16LE(buffer, 0);
  if (sync != kFrameSyncWord) {
    result.error = ParseError::kInvalidSync;
    return result;
  }

  const uint16_t payload_len = ReadU16LE(buffer, 12);
  if (payload_len == 0 || payload_len > kMaxPayloadBytes) {
    result.error = ParseError::kInvalidPayloadLength;
    return result;
  }

  const std::size_t total_len = kHeaderBytes + static_cast<std::size_t>(payload_len) + kCrcBytes;
  if (buffer.size() < total_len) {
    result.error = ParseError::kTruncatedFrame;
    return result;
  }

  const std::size_t crc_offset = kHeaderBytes + static_cast<std::size_t>(payload_len);
  const uint16_t wire_crc = ReadU16LE(buffer, crc_offset);
  const uint16_t computed_crc = frame_router::ComputeCrc16(buffer.subspan(0, crc_offset));
  if (computed_crc != wire_crc) {
    result.error = ParseError::kCrcMismatch;
    return result;
  }

  result.error = ParseError::kNone;
  result.bytes_consumed = total_len;
  result.frame.timestamp_us = ReadU64LE(buffer, 2);
  result.frame.sensor_id = ReadU16LE(buffer, 10);
  result.frame.payload_len = payload_len;
  std::copy_n(buffer.data() + kHeaderBytes, payload_len, result.frame.payload.data());
  return result;
}

}  // namespace telemetry
