#pragma once

#include <atomic>
#include <cstddef>
#include <span>
#include <thread>

#include "frame_router/ring_buffer.hpp"
#include "src/calibration.hpp"
#include "src/frame_parser.hpp"
#include "src/frame_sink.hpp"
#include "src/frame_types.hpp"

namespace telemetry {

class FrameRouter {
 public:
  static constexpr std::size_t kRingCapacity = 256;

  FrameRouter(IFrameSink& sink,
              CalibrationRegistry calibration = CalibrationRegistry::AllviewCityZenDefaults());
  ~FrameRouter();

  FrameRouter(const FrameRouter&) = delete;
  FrameRouter& operator=(const FrameRouter&) = delete;

  // Non-blocking ingestion (real-time mode: drops newest if ring buffer is full).
  ParseResult Ingest(std::span<const std::byte> wire_bytes);

  // Blocking ingestion (lossless offline SIL replay mode).
  ParseResult IngestBlocking(std::span<const std::byte> wire_bytes);

  // Processes a contiguous stream of wire frames with deterministic resync on bad bytes.
  void IngestStreamBlocking(std::span<const std::byte> stream);

  // Closes the ring buffer, drains all queued frames, and joins the worker thread. Idempotent.
  void StopAndDrain();

  [[nodiscard]] RouterStatsSnapshot Stats() const noexcept { return stats_.Snapshot(); }

 private:
  void WorkerLoop();
  void ProcessFrame(const RawFrame& raw);

  IFrameSink& sink_;
  CalibrationRegistry calibration_;
  frame_router::BoundedRingBuffer<RawFrame, kRingCapacity> queue_;
  RouterStats stats_{};
  std::atomic<bool> stopped_{false};
  std::jthread worker_;
};

}  // namespace telemetry
