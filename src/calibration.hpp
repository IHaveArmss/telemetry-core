#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "src/math_3d.hpp"

namespace telemetry {

enum class SensorId : uint16_t {
  kFrontRadar = 0x0100,
  kFrontCamera = 0x0101,
  kFrontLeftCornerRadar = 0x0102,
  kFrontRightCornerRadar = 0x0103,
  kRoofLidar = 0x0104,
};

struct SensorExtrinsics {
  uint16_t sensor_id{0};
  Mat4 sensor_to_vehicle{Mat4::Identity()};
};

// Fixed-capacity registry (zero heap allocations) storing 4x4 sensor extrinsics.
class CalibrationRegistry {
 public:
  static constexpr std::size_t kMaxSensors = 16;

  // Default UTAC 2027 Allview CityZEN / BAW Pony micro-car sensor mounting offsets.
  static CalibrationRegistry AllviewCityZenDefaults() noexcept {
    CalibrationRegistry reg;
    reg.Register(static_cast<uint16_t>(SensorId::kFrontRadar),
                 Mat4::FromEulerZYX(0.0f, 0.0f, 0.0f, {2.55f, 0.00f, 0.48f}));
    reg.Register(static_cast<uint16_t>(SensorId::kFrontCamera),
                 Mat4::FromEulerZYX(0.0f, DegToRad(3.0f), 0.0f, {1.45f, 0.00f, 1.32f}));
    reg.Register(static_cast<uint16_t>(SensorId::kFrontLeftCornerRadar),
                 Mat4::FromEulerZYX(0.0f, 0.0f, DegToRad(45.0f), {2.35f, 0.68f, 0.50f}));
    reg.Register(static_cast<uint16_t>(SensorId::kFrontRightCornerRadar),
                 Mat4::FromEulerZYX(0.0f, 0.0f, DegToRad(-45.0f), {2.35f, -0.68f, 0.50f}));
    reg.Register(static_cast<uint16_t>(SensorId::kRoofLidar),
                 Mat4::FromEulerZYX(0.0f, 0.0f, 0.0f, {1.10f, 0.00f, 1.62f}));
    return reg;
  }

  bool Register(uint16_t sensor_id, const Mat4& extrinsics) noexcept {
    for (std::size_t i = 0; i < count_; ++i) {
      if (entries_[i].sensor_id == sensor_id) {
        entries_[i].sensor_to_vehicle = extrinsics;
        return true;
      }
    }
    if (count_ >= kMaxSensors) {
      return false;
    }
    entries_[count_++] = SensorExtrinsics{sensor_id, extrinsics};
    return true;
  }

  [[nodiscard]] std::optional<Mat4> Lookup(uint16_t sensor_id) const noexcept {
    for (std::size_t i = 0; i < count_; ++i) {
      if (entries_[i].sensor_id == sensor_id) {
        return entries_[i].sensor_to_vehicle;
      }
    }
    return std::nullopt;
  }

 private:
  std::array<SensorExtrinsics, kMaxSensors> entries_{};
  std::size_t count_{0};
};

}  // namespace telemetry
