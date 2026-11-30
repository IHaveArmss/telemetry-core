#pragma once

#include <cstddef>
#include <span>

#include "src/frame_types.hpp"

namespace telemetry {

// Parses and validates a single wire frame from a non-owning byte span.
// Zero heap allocations; never throws.
[[nodiscard]] ParseResult ParseFrame(std::span<const std::byte> buffer) noexcept;

}  // namespace telemetry
