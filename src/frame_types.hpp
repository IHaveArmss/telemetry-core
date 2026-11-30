#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace telemetry {

// Wire framing constants (specs/01-binary-protocol.md).
inline constexpr uint16_t kSyncWord = 0xAA55U;
inline constexpr std::size_t kHeaderBytes = 14;
inline constexpr std::size_t kCrcBytes = 2;
inline constexpr std::size_t kMaxPayloadBytes = 64;
inline constexpr std::size_t kDetectionPayloadBytes = 12;
inline constexpr std::size_t kMinFrameBytes = kHeaderBytes + 1 + kCrcBytes;
inline constexpr std::size_t kMaxFrameBytes =
    kHeaderBytes + kMaxPayloadBytes + kCrcBytes;

// Deterministic parser rejection reasons, checked in exact spec order.
enum class ParseError : uint8_t {
  kNone = 0,
  kTruncatedHeader,       // buffer.size() < kHeaderBytes + kCrcBytes (16)
  kInvalidSync,           // sync != 0xAA55
  kInvalidPayloadLength,  // payload_len == 0 || payload_len > kMaxPayloadBytes
  kTruncatedFrame,        // buffer.size() < kHeaderBytes + payload_len + kCrcBytes
  kCrcMismatch,           // computed CRC-16 != trailing wire CRC-16
};

// Fixed-size, heap-free value type passed across the ring buffer.
// Note: Unlike std::span (which only borrows memory), RawFrame owns a fixed
// 64-byte std::array so it stays valid after the caller's read buffer moves on.
struct RawFrame {
  uint64_t timestamp_us{0};
  uint16_t sensor_id{0};
  uint16_t payload_len{0};
  std::array<std::byte, kMaxPayloadBytes> payload{};
  uint64_t ingest_steady_ns{0};  // Stamped on arrival for latency measurement.
};

// Returned by ParseFrame() instead of throwing exceptions on bad packets.
struct ParseResult {
  ParseError error{ParseError::kTruncatedHeader};
  std::size_t bytes_consumed{0};
  RawFrame frame{};

  [[nodiscard]] constexpr bool ok() const noexcept {
    return error == ParseError::kNone;
  }
};

// 3D vector in meters or meters/second (used in both sensor and vehicle frames).
struct Vec3 {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};

// Unpacked sensor-local obstacle detection (before 3D extrinsic calibration).
struct SensorDetection {
  uint16_t track_id{0};
  Vec3 position_m{};
  Vec3 velocity_m_s{};
  float confidence{0.0f};
  uint8_t object_class{0};
};

// Final output record expressed in ISO 8855 vehicle coordinates (+X fwd, +Y left, +Z up).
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

// Thread-safe atomic telemetry counters owned by FrameRouter.
struct RouterStats {
  std::atomic<uint64_t> frames_parsed{0};
  std::atomic<uint64_t> frames_rejected_parse{0};
  std::atomic<uint64_t> frames_dropped_full{0};
  std::atomic<uint64_t> frames_unknown_sensor{0};
  std::atomic<uint64_t> frames_emitted{0};
};

}  // namespace telemetry
