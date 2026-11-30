#include "src/frame_parser.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <vector>

#include <gtest/gtest.h>

#include "frame_router/crc.hpp"

namespace telemetry {
namespace {

std::vector<std::byte> BuildWireFrame(uint64_t timestamp_us,
                                      uint16_t sensor_id,
                                      std::span<const std::byte> payload) {
  std::vector<std::byte> out;
  out.reserve(kHeaderBytes + payload.size() + kCrcBytes);

  auto push_u16 = [&](uint16_t v) {
    out.push_back(static_cast<std::byte>(v & 0xFFu));
    out.push_back(static_cast<std::byte>((v >> 8) & 0xFFu));
  };
  auto push_u64 = [&](uint64_t v) {
    for (int i = 0; i < 8; ++i) {
      out.push_back(static_cast<std::byte>((v >> (i * 8)) & 0xFFu));
    }
  };

  push_u16(kFrameSyncWord);
  push_u64(timestamp_us);
  push_u16(sensor_id);
  push_u16(static_cast<uint16_t>(payload.size()));
  out.insert(out.end(), payload.begin(), payload.end());

  const uint16_t crc = frame_router::ComputeCrc16(out);
  push_u16(crc);
  return out;
}

class FrameParserTest : public ::testing::Test {
 protected:
  std::array<std::byte, kDetectionPayloadBytes> sample_payload_{
      std::byte{0x07}, std::byte{0x00},  // track_id = 7
      std::byte{0xE8}, std::byte{0x03},  // x_cm = 1000 (10.00 m)
      std::byte{0x00}, std::byte{0x00},  // y_cm = 0
      std::byte{0x32}, std::byte{0x00},  // z_cm = 50 (0.50 m)
      std::byte{0x06}, std::byte{0xFF},  // vx_cm_s = -250 (-2.50 m/s)
      std::byte{0x00},                   // vy_dm_s = 0
      std::byte{0xF1},                   // conf=15 (1.0), class=1
  };
};

TEST_F(FrameParserTest, Crc16MatchesCanonicalCheckVector) {
  constexpr std::string_view kInput = "123456789";
  std::array<std::byte, 9> bytes{};
  std::memcpy(bytes.data(), kInput.data(), bytes.size());
  EXPECT_EQ(frame_router::ComputeCrc16(bytes), 0x29B1u);
}

TEST_F(FrameParserTest, ParsesValidFrameDeterministically) {
  const auto wire = BuildWireFrame(123456789ULL, 0x0100u, sample_payload_);
  const ParseResult res = ParseFrame(wire);

  ASSERT_TRUE(res.ok());
  EXPECT_EQ(res.error, ParseError::kNone);
  EXPECT_EQ(res.bytes_consumed, wire.size());
  EXPECT_EQ(res.frame.timestamp_us, 123456789ULL);
  EXPECT_EQ(res.frame.sensor_id, 0x0100u);
  EXPECT_EQ(res.frame.payload_len, kDetectionPayloadBytes);
  EXPECT_EQ(res.frame.PayloadView()[0], std::byte{0x07});
}

TEST_F(FrameParserTest, RejectsTruncatedHeader) {
  std::array<std::byte, kHeaderBytes + kCrcBytes - 1> tiny{};
  const ParseResult res = ParseFrame(tiny);
  EXPECT_FALSE(res.ok());
  EXPECT_EQ(res.error, ParseError::kTruncatedHeader);
}

TEST_F(FrameParserTest, RejectsInvalidSyncWord) {
  auto wire = BuildWireFrame(1000ULL, 0x0100u, sample_payload_);
  wire[0] = std::byte{0x00};
  const ParseResult res = ParseFrame(wire);
  EXPECT_EQ(res.error, ParseError::kInvalidSync);
}

TEST_F(FrameParserTest, RejectsZeroAndOversizedPayloadLength) {
  auto wire_zero = BuildWireFrame(1000ULL, 0x0100u, sample_payload_);
  wire_zero[12] = std::byte{0x00};
  wire_zero[13] = std::byte{0x00};
  EXPECT_EQ(ParseFrame(wire_zero).error, ParseError::kInvalidPayloadLength);

  auto wire_big = BuildWireFrame(1000ULL, 0x0100u, sample_payload_);
  wire_big[12] = static_cast<std::byte>(kMaxPayloadBytes + 1);
  wire_big[13] = std::byte{0x00};
  EXPECT_EQ(ParseFrame(wire_big).error, ParseError::kInvalidPayloadLength);
}

TEST_F(FrameParserTest, RejectsTruncatedFrame) {
  const auto wire = BuildWireFrame(1000ULL, 0x0100u, sample_payload_);
  const std::span<const std::byte> truncated(wire.data(), wire.size() - 1);
  EXPECT_EQ(ParseFrame(truncated).error, ParseError::kTruncatedFrame);
}

TEST_F(FrameParserTest, RejectsSingleBitCorruptionInHeaderOrPayload) {
  auto wire_hdr = BuildWireFrame(1000ULL, 0x0100u, sample_payload_);
  wire_hdr[4] ^= std::byte{0x01};
  EXPECT_EQ(ParseFrame(wire_hdr).error, ParseError::kCrcMismatch);

  auto wire_pay = BuildWireFrame(1000ULL, 0x0100u, sample_payload_);
  wire_pay[kHeaderBytes + 3] ^= std::byte{0x80};
  EXPECT_EQ(ParseFrame(wire_pay).error, ParseError::kCrcMismatch);
}

}  // namespace
}  // namespace telemetry
