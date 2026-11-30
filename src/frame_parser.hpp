#pragma once

#include <cstddef>
#include <span>

#include "src/frame_types.hpp"

namespace telemetry {

// Parses a single wire frame from the front of `buffer` without heap
// allocations or exceptions.
//
// Validation order (specs/01-binary-protocol.md):
//   1. kTruncatedHeader      (buffer.size() < 16)
//   2. kInvalidSync          (sync != 0xAA55)
//   3. kInvalidPayloadLength (payload_len == 0 || payload_len > 64)
//   4. kTruncatedFrame       (buffer.size() < 14 + payload_len + 2)
//   5. kCrcMismatch          (computed CRC-16 != trailing wire CRC-16)
//
// On success, `result.ok()` is true and `result.bytes_consumed` tells the
// stream caller how many bytes to advance `buffer.subspan(...)`.
[[nodiscard]] ParseResult ParseFrame(std::span<const std::byte> buffer) noexcept;

}  // namespace telemetry
