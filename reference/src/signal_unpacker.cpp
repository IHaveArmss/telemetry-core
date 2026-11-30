#include "src/signal_unpacker.hpp"

#include <cstdint>

namespace telemetry {

namespace {

constexpr uint16_t ReadU16LE(std::span<const std::byte> buf, std::size_t offset) noexcept {
  const auto b0 = std::to_integer<uint16_t>(buf[offset]);
  const auto b1 = std::to_integer<uint16_t>(buf[offset + 1]);
  return static_cast<uint16_t>(b0 | (b1 << 8));
}

constexpr int16_t ReadI16LE(std::span<const std::byte> buf, std::size_t offset) noexcept {
  return static_cast<int16_t>(ReadU16LE(buf, offset));
}

}  // namespace

std::optional<SensorDetection> UnpackDetectionPayload(
    std::span<const std::byte> payload) noexcept {
  if (payload.size() != kDetectionPayloadBytes) {
    return std::nullopt;
  }

  const uint16_t track_id = ReadU16LE(payload, 0);
  const int16_t x_cm = ReadI16LE(payload, 2);
  const int16_t y_cm = ReadI16LE(payload, 4);
  const int16_t z_cm = ReadI16LE(payload, 6);
  const int16_t vx_cm_s = ReadI16LE(payload, 8);
  const auto vy_dm_s = static_cast<int8_t>(std::to_integer<uint8_t>(payload[10]));
  const uint8_t meta_bits = std::to_integer<uint8_t>(payload[11]);

  const auto object_class = static_cast<uint8_t>(meta_bits & 0x0Fu);
  const auto confidence_4bit = static_cast<uint8_t>((meta_bits >> 4) & 0x0Fu);

  return SensorDetection{
      .track_id = track_id,
      .position_m =
          Vec3{
              .x = static_cast<float>(x_cm) * 0.01f,
              .y = static_cast<float>(y_cm) * 0.01f,
              .z = static_cast<float>(z_cm) * 0.01f,
          },
      .velocity_m_s =
          Vec3{
              .x = static_cast<float>(vx_cm_s) * 0.01f,
              .y = static_cast<float>(vy_dm_s) * 0.1f,
              .z = 0.0f,
          },
      .confidence = static_cast<float>(confidence_4bit) / 15.0f,
      .object_class = object_class,
  };
}

}  // namespace telemetry
