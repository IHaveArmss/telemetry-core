#pragma once

#include <cstdio>
#include <ostream>
#include <vector>

#include "src/frame_types.hpp"

namespace telemetry {

// Hardware-decoupled output interface: production loggers or GMock stubs.
class IFrameSink {
 public:
  virtual ~IFrameSink() = default;
  virtual void OnObjectDetected(const VehicleDetectedObject& obj) = 0;
};

// Lightweight JSONL sink for offline SIL replay output & latency tracking.
class JsonlFrameSink final : public IFrameSink {
 public:
  explicit JsonlFrameSink(std::ostream& out, bool record_latencies = true)
      : out_(out), record_latencies_(record_latencies) {}

  void OnObjectDetected(const VehicleDetectedObject& obj) override {
    char buf[256];
    const int n = std::snprintf(
        buf, sizeof(buf),
        "{\"ts_us\":%llu,\"sensor_id\":%u,\"track_id\":%u,"
        "\"x\":%.5f,\"y\":%.5f,\"z\":%.5f,"
        "\"vx\":%.5f,\"vy\":%.5f,"
        "\"conf\":%.4f,\"cls\":%u,\"latency_ns\":%llu}\n",
        static_cast<unsigned long long>(obj.timestamp_us),
        static_cast<unsigned>(obj.sensor_id),
        static_cast<unsigned>(obj.track_id),
        static_cast<double>(obj.position_m.x),
        static_cast<double>(obj.position_m.y),
        static_cast<double>(obj.position_m.z),
        static_cast<double>(obj.velocity_m_s.x),
        static_cast<double>(obj.velocity_m_s.y),
        static_cast<double>(obj.confidence),
        static_cast<unsigned>(obj.object_class),
        static_cast<unsigned long long>(obj.processing_latency_ns));
    if (n > 0) {
      out_.write(buf, static_cast<std::streamsize>(n));
    }
    if (record_latencies_) {
      latencies_ns_.push_back(obj.processing_latency_ns);
    }
  }

  [[nodiscard]] const std::vector<uint64_t>& LatenciesNs() const noexcept {
    return latencies_ns_;
  }

 private:
  std::ostream& out_;
  bool record_latencies_{true};
  std::vector<uint64_t> latencies_ns_;
};

}  // namespace telemetry
