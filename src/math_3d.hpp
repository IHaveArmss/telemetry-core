#pragma once

#include <array>
#include <cmath>
#include <numbers>

#include "src/frame_types.hpp"

namespace telemetry {

constexpr float DegToRad(float deg) noexcept {
  return deg * (std::numbers::pi_v<float> / 180.0f);
}

// Row-major 4x4 homogeneous transformation matrix (sensor frame -> ISO 8855 vehicle frame).
struct Mat4 {
  std::array<float, 16> m{};

  static constexpr Mat4 Identity() noexcept {
    return Mat4{{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    }};
  }

  // Builds T = [R_z(yaw) * R_y(pitch) * R_x(roll) | t; 0 0 0 1].
  static Mat4 FromEulerZYX(float roll_rad,
                           float pitch_rad,
                           float yaw_rad,
                           Vec3 translation_m) noexcept {
    const float cr = std::cos(roll_rad);
    const float sr = std::sin(roll_rad);
    const float cp = std::cos(pitch_rad);
    const float sp = std::sin(pitch_rad);
    const float cy = std::cos(yaw_rad);
    const float sy = std::sin(yaw_rad);

    return Mat4{{
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, translation_m.x,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, translation_m.y,
        -sp,     cp * sr,                cp * cr,                translation_m.z,
        0.0f,    0.0f,                   0.0f,                   1.0f,
    }};
  }
};

// Transforms a 3D point (applies rotation + translation: R*p + t).
constexpr Vec3 TransformPoint(const Mat4& t, const Vec3& p) noexcept {
  return Vec3{
      .x = t.m[0] * p.x + t.m[1] * p.y + t.m[2] * p.z + t.m[3],
      .y = t.m[4] * p.x + t.m[5] * p.y + t.m[6] * p.z + t.m[7],
      .z = t.m[8] * p.x + t.m[9] * p.y + t.m[10] * p.z + t.m[11],
  };
}

// Transforms a 3D velocity/direction vector (applies rotation only: R*v).
constexpr Vec3 TransformVector(const Mat4& t, const Vec3& v) noexcept {
  return Vec3{
      .x = t.m[0] * v.x + t.m[1] * v.y + t.m[2] * v.z,
      .y = t.m[4] * v.x + t.m[5] * v.y + t.m[6] * v.z,
      .z = t.m[8] * v.x + t.m[9] * v.y + t.m[10] * v.z,
  };
}

}  // namespace telemetry
