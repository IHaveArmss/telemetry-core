#pragma once

#include <cstddef>
#include <optional>
#include <span>

#include "src/frame_types.hpp"

namespace telemetry {

// Unpacks a 12-byte fixed-point CAN/sensor object detection payload into SI units.
// Returns std::nullopt if payload.size() != kDetectionPayloadBytes.
[[nodiscard]] std::optional<SensorDetection> UnpackDetectionPayload(
    std::span<const std::byte> payload) noexcept;

}  // namespace telemetry
