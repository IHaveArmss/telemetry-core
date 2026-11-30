#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace telemetry {

inline constexpr uint16_t kFrameSyncWord = 0xAA55u;
inline constexpr std::size_t kHeaderBytes = 14;
inline constexpr std::size_t kCrcBytes = 2;
inline constexpr std::size_t kMaxPayloadBytes = 64;
inline constexpr std::size_t kDetectionPayloadBytes = 12;

enum class ParseError : uint8_t {
  kNone = 0,
  kTruncatedHeader,
  kInvalidSync,
  kInvalidPayloadLength,
  kTruncatedFrame,
  kCrcMismatch,
};

struct RawFrame {
  uint64_t timestamp_us{0};
  uint64_t ingest_steady_ns{0};
  uint16_t sensor_id{0};
  uint16_t payload_len{0};
  std::array<std::byte, kMaxPayloadBytes> payload{};

  [[nodiscard]] std::span<const std::byte> PayloadView() const noexcept {
    return std::span<const std::byte>(payload.data(), payload_len);
  }
};

struct ParseResult {
  ParseError error{ParseError::kNone};
  std::size_t bytes_consumed{0};
  RawFrame frame{};

  [[nodiscard]] constexpr bool ok() const noexcept {
    return error == ParseError::kNone;
  }
};

struct Vec3 {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};

struct SensorDetection {
  uint16_t track_id{0};
  Vec3 position_m{};
  Vec3 velocity_m_s{};
  float confidence{0.0f};
  uint8_t object_class{0};
};

struct VehicleDetectedObject {
  uint64_t timestamp_us{0};
  uint16_t sensor_id{0};
  uint16_t track_id{0};
  Vec3 position_m{};
  Vec3 velocity_m_s{};
  float confidence{0.0f};
  uint8_t object_class{0};
  uint64_t processing_latency_ns{0};
};

struct RouterStatsSnapshot {
  uint64_t frames_parsed{0};
  uint64_t frames_rejected_parse{0};
  uint64_t frames_dropped_full{0};
  uint64_t frames_unknown_sensor{0};
  uint64_t frames_emitted{0};
};

struct RouterStats {
  std::atomic<uint64_t> frames_parsed{0};
  std::atomic<uint64_t> frames_rejected_parse{0};
  std::atomic<uint64_t> frames_dropped_full{0};
  std::atomic<uint64_t> frames_unknown_sensor{0};
  std::atomic<uint64_t> frames_emitted{0};

  [[nodiscard]] RouterStatsSnapshot Snapshot() const noexcept {
    return {
        .frames_parsed = frames_parsed.load(std::memory_order_relaxed),
        .frames_rejected_parse = frames_rejected_parse.load(std::memory_order_relaxed),
        .frames_dropped_full = frames_dropped_full.load(std::memory_order_relaxed),
        .frames_unknown_sensor = frames_unknown_sensor.load(std::memory_order_relaxed),
        .frames_emitted = frames_emitted.load(std::memory_order_relaxed),
    };
  }
};

}  // namespace telemetry
