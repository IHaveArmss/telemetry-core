#include "src/frame_parser.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include <gtest/gtest.h>

#include "src/crc16.hpp"

namespace telemetry {
namespace {

// Test fixture (`TEST_F`) gives every test case a clean helper to build
// valid little-endian wire frames matching specs/01-binary-protocol.md.
class FrameParserTest : public ::testing::Test {
 protected:
  static void AppendUint16Le(std::vector<std::byte>& out, uint16_t v) {
    out.push_back(static_cast<std::byte>(v & 0xFFU));
    out.push_back(static_cast<std::byte>((v >> 8U) & 0xFFU));
  }

  static void AppendUint64Le(std::vector<std::byte>& out, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
      out.push_back(static_cast<std::byte>((v >> (i * 8)) & 0xFFU));
    }
  }

  // Builds a complete wire frame: [sync][ts][sensor_id][len][payload][crc16].
  static std::vector<std::byte> BuildWireFrame(
      uint64_t timestamp_us, uint16_t sensor_id,
      std::span<const std::byte> payload) {
    std::vector<std::byte> frame;
    frame.reserve(kHeaderBytes + payload.size() + kCrcBytes);

    AppendUint16Le(frame, kSyncWord);
    AppendUint64Le(frame, timestamp_us);
    AppendUint16Le(frame, sensor_id);
    AppendUint16Le(frame, static_cast<uint16_t>(payload.size()));
    frame.insert(frame.end(), payload.begin(), payload.end());

    const uint16_t crc = ComputeCrc16(frame);
    AppendUint16Le(frame, crc);
    return frame;
  }

  static std::array<std::byte, kDetectionPayloadBytes> MakeSamplePayload() {
    std::array<std::byte, kDetectionPayloadBytes> p{};
    for (std::size_t i = 0; i < p.size(); ++i) {
      p[i] = static_cast<std::byte>(0x10U + i);
    }
    return p;
  }
};

TEST_F(FrameParserTest, Crc16MatchesStandardCheckVector) {
  // Mandatory check value from specs/01-binary-protocol.md:
  // CRC-16/CCITT-FALSE of ASCII "123456789" MUST equal 0x29B1.
  constexpr std::string_view kVector = "123456789";
  const auto bytes = std::as_bytes(std::span(kVector.data(), kVector.size()));
  EXPECT_EQ(ComputeCrc16(bytes), 0x29B1U);
}

TEST_F(FrameParserTest, ParsesValid12ByteDetectionFrame) {
  const auto payload = MakeSamplePayload();
  const auto wire = BuildWireFrame(123456789ULL, 0x0100U, payload);

  const ParseResult result = ParseFrame(wire);
  ASSERT_TRUE(result.ok());
  EXPECT_EQ(result.error, ParseError::kNone);
  EXPECT_EQ(result.bytes_consumed, kHeaderBytes + kDetectionPayloadBytes + kCrcBytes);
  EXPECT_EQ(result.frame.timestamp_us, 123456789ULL);
  EXPECT_EQ(result.frame.sensor_id, 0x0100U);
  EXPECT_EQ(result.frame.payload_len, kDetectionPayloadBytes);

  for (std::size_t i = 0; i < payload.size(); ++i) {
    EXPECT_EQ(result.frame.payload[i], payload[i]);
  }
}

TEST_F(FrameParserTest, ParsesOnlyFirstFrameWhenStreamHasTrailingBytes) {
  const auto payload = MakeSamplePayload();
  auto stream = BuildWireFrame(5000ULL, 0x0102U, payload);
  const std::size_t first_frame_size = stream.size();
  // Append extra trailing bytes (e.g., start of next packet).
  stream.push_back(std::byte{0x55});
  stream.push_back(std::byte{0xAA});

  const ParseResult result = ParseFrame(stream);
  ASSERT_TRUE(result.ok());
  EXPECT_EQ(result.bytes_consumed, first_frame_size);
}

TEST_F(FrameParserTest, RejectsTruncatedHeader) {
  std::array<std::byte, 15> too_short{};
  EXPECT_EQ(ParseFrame({}).error, ParseError::kTruncatedHeader);
  EXPECT_EQ(ParseFrame(too_short).error, ParseError::kTruncatedHeader);
}

TEST_F(FrameParserTest, RejectsInvalidSyncWord) {
  const auto payload = MakeSamplePayload();
  auto wire = BuildWireFrame(1000ULL, 0x0100U, payload);
  wire[0] = std::byte{0x00};  // Corrupt sync byte 0x55 -> 0x00.

  const ParseResult result = ParseFrame(wire);
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.error, ParseError::kInvalidSync);
}

TEST_F(FrameParserTest, RejectsZeroOrOversizedPayloadLength) {
  const auto payload = MakeSamplePayload();

  // Case 1: payload_len == 0 (offset 12..13)
  auto zero_len = BuildWireFrame(1000ULL, 0x0100U, payload);
  zero_len[12] = std::byte{0x00};
  zero_len[13] = std::byte{0x00};
  EXPECT_EQ(ParseFrame(zero_len).error, ParseError::kInvalidPayloadLength);

  // Case 2: payload_len == 65 (> kMaxPayloadBytes == 64)
  auto oversized = BuildWireFrame(1000ULL, 0x0100U, payload);
  oversized[12] = std::byte{65};
  oversized[13] = std::byte{0x00};
  EXPECT_EQ(ParseFrame(oversized).error, ParseError::kInvalidPayloadLength);
}

TEST_F(FrameParserTest, RejectsTruncatedFrameBodyOrCrc) {
  const auto payload = MakeSamplePayload();
  auto wire = BuildWireFrame(1000ULL, 0x0100U, payload);
  // Drop the last byte of CRC trailer -> total size 27 < 28.
  wire.pop_back();

  EXPECT_EQ(ParseFrame(wire).error, ParseError::kTruncatedFrame);
}

TEST_F(FrameParserTest, RejectsSingleBitFlipInHeaderOrPayload) {
  const auto payload = MakeSamplePayload();

  // Flip 1 bit in timestamp (header offset 2).
  auto bad_header = BuildWireFrame(1000ULL, 0x0100U, payload);
  bad_header[2] ^= std::byte{0x01};
  EXPECT_EQ(ParseFrame(bad_header).error, ParseError::kCrcMismatch);

  // Flip 1 bit in payload (offset 14).
  auto bad_payload = BuildWireFrame(1000ULL, 0x0100U, payload);
  bad_payload[14] ^= std::byte{0x80};
  EXPECT_EQ(ParseFrame(bad_payload).error, ParseError::kCrcMismatch);

  // Flip 1 bit in trailing wire CRC itself.
  auto bad_crc = BuildWireFrame(1000ULL, 0x0100U, payload);
  bad_crc.back() ^= std::byte{0x01};
  EXPECT_EQ(ParseFrame(bad_crc).error, ParseError::kCrcMismatch);
}

}  // namespace
}  // namespace telemetry
