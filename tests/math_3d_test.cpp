#include "src/math_3d.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <sstream>

#include <gtest/gtest.h>

#include "src/calibration.hpp"
#include "src/calibration_loader.hpp"
#include "src/signal_unpacker.hpp"

namespace telemetry {
namespace {

constexpr float kTol = 1e-4f;

class Math3DTest : public ::testing::Test {};

TEST_F(Math3DTest, IdentityLeavesPointAndVectorUnchanged) {
  const Mat4 id = Mat4::Identity();
  const Vec3 p{10.5f, -2.25f, 0.75f};
  const Vec3 tp = TransformPoint(id, p);
  const Vec3 tv = TransformVector(id, p);

  EXPECT_NEAR(tp.x, p.x, kTol);
  EXPECT_NEAR(tp.y, p.y, kTol);
  EXPECT_NEAR(tp.z, p.z, kTol);
  EXPECT_NEAR(tv.x, p.x, kTol);
  EXPECT_NEAR(tv.y, p.y, kTol);
  EXPECT_NEAR(tv.z, p.z, kTol);
}

TEST_F(Math3DTest, BoundaryRotationsFollowIso8855RightHandRule) {
  // +90 deg yaw about +Z maps sensor +X -> vehicle +Y (left)
  const Mat4 yaw_p90 = Mat4::FromEulerZYX(0.0f, 0.0f, DegToRad(90.0f), {});
  const Vec3 p1 = TransformPoint(yaw_p90, {1.0f, 0.0f, 0.0f});
  EXPECT_NEAR(p1.x, 0.0f, kTol);
  EXPECT_NEAR(p1.y, 1.0f, kTol);
  EXPECT_NEAR(p1.z, 0.0f, kTol);

  // -90 deg yaw maps sensor +X -> vehicle -Y (right)
  const Mat4 yaw_n90 = Mat4::FromEulerZYX(0.0f, 0.0f, DegToRad(-90.0f), {});
  const Vec3 p2 = TransformPoint(yaw_n90, {1.0f, 0.0f, 0.0f});
  EXPECT_NEAR(p2.x, 0.0f, kTol);
  EXPECT_NEAR(p2.y, -1.0f, kTol);
  EXPECT_NEAR(p2.z, 0.0f, kTol);

  // 180 deg yaw maps sensor +X -> vehicle -X
  const Mat4 yaw_180 = Mat4::FromEulerZYX(0.0f, 0.0f, DegToRad(180.0f), {});
  const Vec3 p3 = TransformPoint(yaw_180, {2.0f, 0.0f, 0.0f});
  EXPECT_NEAR(p3.x, -2.0f, kTol);
  EXPECT_NEAR(p3.y, 0.0f, kTol);
  EXPECT_NEAR(p3.z, 0.0f, kTol);

  // +90 deg pitch about +Y maps sensor +X -> vehicle -Z (nose down)
  const Mat4 pitch_p90 = Mat4::FromEulerZYX(0.0f, DegToRad(90.0f), 0.0f, {});
  const Vec3 p4 = TransformPoint(pitch_p90, {1.0f, 0.0f, 0.0f});
  EXPECT_NEAR(p4.x, 0.0f, kTol);
  EXPECT_NEAR(p4.y, 0.0f, kTol);
  EXPECT_NEAR(p4.z, -1.0f, kTol);

  // +90 deg roll about +X maps sensor +Y -> vehicle +Z
  const Mat4 roll_p90 = Mat4::FromEulerZYX(DegToRad(90.0f), 0.0f, 0.0f, {});
  const Vec3 p5 = TransformPoint(roll_p90, {0.0f, 1.0f, 0.0f});
  EXPECT_NEAR(p5.x, 0.0f, kTol);
  EXPECT_NEAR(p5.y, 0.0f, kTol);
  EXPECT_NEAR(p5.z, 1.0f, kTol);
}

TEST_F(Math3DTest, VelocityVectorIsTranslationInvariant) {
  const Mat4 m = Mat4::FromEulerZYX(0.0f, 0.0f, DegToRad(90.0f), {2.55f, 0.68f, 0.50f});
  const Vec3 v = TransformVector(m, {5.0f, 0.0f, 0.0f});
  EXPECT_NEAR(v.x, 0.0f, kTol);
  EXPECT_NEAR(v.y, 5.0f, kTol);
  EXPECT_NEAR(v.z, 0.0f, kTol);
}

TEST_F(Math3DTest, AllviewCityZenFrontLeftCornerRadarExtrinsics) {
  const auto reg = CalibrationRegistry::AllviewCityZenDefaults();
  const auto mat = reg.Lookup(static_cast<uint16_t>(SensorId::kFrontLeftCornerRadar));
  ASSERT_TRUE(mat.has_value());

  // Target 10m straight ahead of the +45 deg front-left corner radar
  const Vec3 veh = TransformPoint(*mat, {10.0f, 0.0f, 0.0f});
  const float expected_d = 10.0f * std::sqrt(2.0f) * 0.5f;
  EXPECT_NEAR(veh.x, 2.35f + expected_d, kTol);
  EXPECT_NEAR(veh.y, 0.68f + expected_d, kTol);
  EXPECT_NEAR(veh.z, 0.50f, kTol);
}

TEST_F(Math3DTest, UnpacksSignedFixedPointAndBitfieldPayload) {
  const std::array<std::byte, kDetectionPayloadBytes> payload{
      std::byte{0x2A}, std::byte{0x00},  // track_id = 42
      std::byte{0xD0}, std::byte{0x07},  // x_cm = 2000 -> 20.00 m
      std::byte{0x38}, std::byte{0xFF},  // y_cm = -200 -> -2.00 m
      std::byte{0x1E}, std::byte{0x00},  // z_cm = 30 -> 0.30 m
      std::byte{0x70}, std::byte{0xFE},  // vx_cm_s = -400 -> -4.00 m/s
      std::byte{0xF6},                   // vy_dm_s = -10 -> -1.0 m/s
      std::byte{0xC3},                   // conf=12 (0.8), class=3
  };
  const auto det = UnpackDetectionPayload(payload);
  ASSERT_TRUE(det.has_value());
  EXPECT_EQ(det->track_id, 42u);
  EXPECT_NEAR(det->position_m.x, 20.0f, kTol);
  EXPECT_NEAR(det->position_m.y, -2.0f, kTol);
  EXPECT_NEAR(det->position_m.z, 0.30f, kTol);
  EXPECT_NEAR(det->velocity_m_s.x, -4.0f, kTol);
  EXPECT_NEAR(det->velocity_m_s.y, -1.0f, kTol);
  EXPECT_NEAR(det->confidence, 12.0f / 15.0f, kTol);
  EXPECT_EQ(det->object_class, 3u);

  EXPECT_FALSE(UnpackDetectionPayload(std::span<const std::byte>(payload.data(), 5)).has_value());
}

TEST_F(Math3DTest, LoadsMultiVehicleCalibrationFromCsvStream) {
  std::istringstream csv(
      "# Custom vehicle calibration\n"
      "\n"
      "0x0100, 3.70, 0.00, 0.52, 0.0, 0.0, 0.0\n"
      "258, 3.45, 0.85, 0.55, 0.0, 0.0, 90.0\n");

  const auto reg = LoadCalibrationFromStream(csv);
  ASSERT_TRUE(reg.has_value());

  const auto front = reg->Lookup(0x0100u);
  ASSERT_TRUE(front.has_value());
  const Vec3 p_front = TransformPoint(*front, {10.0f, 0.0f, 0.0f});
  EXPECT_NEAR(p_front.x, 13.70f, kTol);
  EXPECT_NEAR(p_front.z, 0.52f, kTol);

  const auto corner = reg->Lookup(258u);
  ASSERT_TRUE(corner.has_value());
  const Vec3 p_corner = TransformPoint(*corner, {1.0f, 0.0f, 0.0f});
  EXPECT_NEAR(p_corner.x, 3.45f, kTol);
  EXPECT_NEAR(p_corner.y, 1.85f, kTol);
}

TEST_F(Math3DTest, RejectsMalformedOrEmptyCalibrationCsv) {
  std::istringstream bad_cols("0x0100, 1.0, 2.0\n");
  EXPECT_FALSE(LoadCalibrationFromStream(bad_cols).has_value());

  std::istringstream empty_csv("# only comments\n\n");
  EXPECT_FALSE(LoadCalibrationFromStream(empty_csv).has_value());

  EXPECT_FALSE(LoadCalibrationFromFile("/nonexistent/calibration.csv").has_value());
}

}  // namespace
}  // namespace telemetry
