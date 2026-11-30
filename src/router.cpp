#include "src/router.hpp"

#include <chrono>
#include <cstdint>

#include "src/math_3d.hpp"
#include "src/signal_unpacker.hpp"

namespace telemetry {

namespace {

uint64_t SteadyNowNs() noexcept {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

}  // namespace

FrameRouter::FrameRouter(IFrameSink& sink, CalibrationRegistry calibration)
    : sink_(sink),
      calibration_(calibration),
      worker_([this]() { WorkerLoop(); }) {}

FrameRouter::~FrameRouter() {
  StopAndDrain();
}

ParseResult FrameRouter::Ingest(std::span<const std::byte> wire_bytes) {
  ParseResult res = ParseFrame(wire_bytes);
  if (!res.ok()) {
    stats_.frames_rejected_parse.fetch_add(1, std::memory_order_relaxed);
    return res;
  }

  stats_.frames_parsed.fetch_add(1, std::memory_order_relaxed);
  res.frame.ingest_steady_ns = SteadyNowNs();
  if (!queue_.TryPush(res.frame)) {
    stats_.frames_dropped_full.fetch_add(1, std::memory_order_relaxed);
  }
  return res;
}

ParseResult FrameRouter::IngestBlocking(std::span<const std::byte> wire_bytes) {
  ParseResult res = ParseFrame(wire_bytes);
  if (!res.ok()) {
    stats_.frames_rejected_parse.fetch_add(1, std::memory_order_relaxed);
    return res;
  }

  stats_.frames_parsed.fetch_add(1, std::memory_order_relaxed);
  res.frame.ingest_steady_ns = SteadyNowNs();
  if (!queue_.PushBlocking(res.frame)) {
    stats_.frames_dropped_full.fetch_add(1, std::memory_order_relaxed);
  }
  return res;
}

void FrameRouter::IngestStreamBlocking(std::span<const std::byte> stream) {
  std::size_t offset = 0;
  while (offset < stream.size()) {
    const auto slice = stream.subspan(offset);
    const ParseResult res = IngestBlocking(slice);
    if (res.ok()) {
      offset += res.bytes_consumed;
    } else if (res.error == ParseError::kTruncatedHeader ||
               res.error == ParseError::kTruncatedFrame) {
      // Cannot recover a complete frame from remaining tail bytes.
      break;
    } else {
      // Invalid sync, bad length, or CRC mismatch: advance 1 byte to resynchronize.
      offset += 1;
    }
  }
}

void FrameRouter::StopAndDrain() {
  bool expected = false;
  if (!stopped_.compare_exchange_strong(expected, true)) {
    return;
  }
  queue_.Close();
  if (worker_.joinable()) {
    worker_.join();
  }
}

void FrameRouter::WorkerLoop() {
  while (auto frame = queue_.PopBlocking()) {
    ProcessFrame(*frame);
  }
}

void FrameRouter::ProcessFrame(const RawFrame& raw) {
  const auto extrinsics = calibration_.Lookup(raw.sensor_id);
  if (!extrinsics.has_value()) {
    stats_.frames_unknown_sensor.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  const auto detection = UnpackDetectionPayload(raw.PayloadView());
  if (!detection.has_value()) {
    stats_.frames_rejected_parse.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  const uint64_t emit_ns = SteadyNowNs();
  const uint64_t latency_ns =
      (emit_ns >= raw.ingest_steady_ns) ? (emit_ns - raw.ingest_steady_ns) : 0u;

  const VehicleDetectedObject out{
      .timestamp_us = raw.timestamp_us,
      .sensor_id = raw.sensor_id,
      .track_id = detection->track_id,
      .position_m = TransformPoint(*extrinsics, detection->position_m),
      .velocity_m_s = TransformVector(*extrinsics, detection->velocity_m_s),
      .confidence = detection->confidence,
      .object_class = detection->object_class,
      .processing_latency_ns = latency_ns,
  };

  sink_.OnObjectDetected(out);
  stats_.frames_emitted.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace telemetry
