#include "src/router.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "frame_router/crc.hpp"

namespace telemetry {
namespace {

using ::testing::AllOf;
using ::testing::Field;
using ::testing::FloatNear;

class MockFrameSink : public IFrameSink {
 public:
  MOCK_METHOD(void, OnObjectDetected, (const VehicleDetectedObject& obj), (override));
};

std::vector<std::byte> MakeDetectionWireFrame(uint64_t ts_us,
                                              uint16_t sensor_id,
                                              uint16_t track_id,
                                              int16_t x_cm,
                                              int16_t y_cm,
                                              int16_t z_cm,
                                              int16_t vx_cm_s,
                                              int8_t vy_dm_s,
                                              uint8_t conf_4bit,
                                              uint8_t obj_class) {
  std::vector<std::byte> buf;
  buf.reserve(kHeaderBytes + kDetectionPayloadBytes + kCrcBytes);

  auto push_u16 = [&](uint16_t v) {
    buf.push_back(static_cast<std::byte>(v & 0xFFu));
    buf.push_back(static_cast<std::byte>((v >> 8) & 0xFFu));
  };
  auto push_u64 = [&](uint64_t v) {
    for (int i = 0; i < 8; ++i) {
      buf.push_back(static_cast<std::byte>((v >> (i * 8)) & 0xFFu));
    }
  };

  push_u16(kFrameSyncWord);
  push_u64(ts_us);
  push_u16(sensor_id);
  push_u16(static_cast<uint16_t>(kDetectionPayloadBytes));

  push_u16(track_id);
  push_u16(static_cast<uint16_t>(x_cm));
  push_u16(static_cast<uint16_t>(y_cm));
  push_u16(static_cast<uint16_t>(z_cm));
  push_u16(static_cast<uint16_t>(vx_cm_s));
  buf.push_back(static_cast<std::byte>(static_cast<uint8_t>(vy_dm_s)));
  buf.push_back(static_cast<std::byte>(((conf_4bit & 0x0Fu) << 4) | (obj_class & 0x0Fu)));

  const uint16_t crc = frame_router::ComputeCrc16(buf);
  push_u16(crc);
  return buf;
}

class RouterTest : public ::testing::Test {
 protected:
  ::testing::StrictMock<MockFrameSink> mock_sink_;
};

TEST_F(RouterTest, RoutesValidFrameAndAppliesAllviewFrontRadarExtrinsics) {
  // FrontRadar offset: (+2.55, 0.00, +0.48), zero rotation.
  // Sensor detection: (10.00, -1.00, 0.00) -> Vehicle: (12.55, -1.00, 0.48)
  EXPECT_CALL(
      mock_sink_,
      OnObjectDetected(AllOf(
          Field(&VehicleDetectedObject::timestamp_us, 5000ULL),
          Field(&VehicleDetectedObject::sensor_id,
                static_cast<uint16_t>(SensorId::kFrontRadar)),
          Field(&VehicleDetectedObject::track_id, 9u),
          Field(&VehicleDetectedObject::position_m,
                AllOf(Field(&Vec3::x, FloatNear(12.55f, 1e-4f)),
                      Field(&Vec3::y, FloatNear(-1.00f, 1e-4f)),
                      Field(&Vec3::z, FloatNear(0.48f, 1e-4f)))),
          Field(&VehicleDetectedObject::velocity_m_s,
                AllOf(Field(&Vec3::x, FloatNear(-3.00f, 1e-4f)),
                      Field(&Vec3::y, FloatNear(0.50f, 1e-4f)))))))
      .Times(1);

  FrameRouter router(mock_sink_);
  const auto frame = MakeDetectionWireFrame(
      5000ULL, static_cast<uint16_t>(SensorId::kFrontRadar), 9u, 1000, -100, 0, -300, 5, 15, 1);

  ASSERT_TRUE(router.IngestBlocking(frame).ok());
  router.StopAndDrain();

  const auto stats = router.Stats();
  EXPECT_EQ(stats.frames_parsed, 1u);
  EXPECT_EQ(stats.frames_emitted, 1u);
  EXPECT_EQ(stats.frames_rejected_parse, 0u);
}

TEST_F(RouterTest, RejectsCorruptedAndUnknownSensorFramesWithoutInvokingSink) {
  FrameRouter router(mock_sink_);

  auto bad_crc = MakeDetectionWireFrame(
      1000ULL, static_cast<uint16_t>(SensorId::kFrontRadar), 1u, 500, 0, 0, 0, 0, 15, 1);
  bad_crc[16] ^= std::byte{0xFF};
  EXPECT_EQ(router.IngestBlocking(bad_crc).error, ParseError::kCrcMismatch);

  const auto unknown_sensor =
      MakeDetectionWireFrame(2000ULL, 0x9999u, 2u, 500, 0, 0, 0, 0, 15, 1);
  EXPECT_TRUE(router.IngestBlocking(unknown_sensor).ok());

  router.StopAndDrain();
  const auto stats = router.Stats();
  EXPECT_EQ(stats.frames_rejected_parse, 1u);
  EXPECT_EQ(stats.frames_unknown_sensor, 1u);
  EXPECT_EQ(stats.frames_emitted, 0u);
}

TEST_F(RouterTest, StreamResynchronizesAfterGarbageBytes) {
  EXPECT_CALL(mock_sink_, OnObjectDetected(Field(&VehicleDetectedObject::track_id, 11u))).Times(1);
  EXPECT_CALL(mock_sink_, OnObjectDetected(Field(&VehicleDetectedObject::track_id, 22u))).Times(1);

  const auto f1 = MakeDetectionWireFrame(
      1000ULL, static_cast<uint16_t>(SensorId::kFrontRadar), 11u, 500, 0, 0, 0, 0, 15, 1);
  const auto f2 = MakeDetectionWireFrame(
      2000ULL, static_cast<uint16_t>(SensorId::kRoofLidar), 22u, 800, 0, 0, 0, 0, 15, 2);

  std::vector<std::byte> stream;
  stream.insert(stream.end(), f1.begin(), f1.end());
  stream.push_back(std::byte{0xDE});
  stream.push_back(std::byte{0xAD});
  stream.push_back(std::byte{0xBE});
  stream.push_back(std::byte{0xEF});
  stream.insert(stream.end(), f2.begin(), f2.end());

  FrameRouter router(mock_sink_);
  router.IngestStreamBlocking(stream);
  router.StopAndDrain();

  const auto stats = router.Stats();
  EXPECT_EQ(stats.frames_emitted, 2u);
  EXPECT_EQ(stats.frames_rejected_parse, 4u);
}

}  // namespace
}  // namespace telemetry
