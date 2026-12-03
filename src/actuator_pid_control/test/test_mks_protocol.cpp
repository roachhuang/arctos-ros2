/**
 * @file test_mks_protocol.cpp
 * @brief Byte-level tests for the MKS SERVO42D / 57D frame encoders and decoders.
 */
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "actuator_pid_control/mks_protocol.hpp"

using namespace actuator_pid_control::mks;

namespace
{
/** @brief The first dlc bytes of a frame, for readable comparisons. */
std::vector<uint8_t> bytes(const Frame & f) { return {f.data.begin(), f.data.begin() + f.dlc}; }

/** @brief Build a received frame from raw bytes. */
Frame rx(uint32_t id, std::vector<uint8_t> b)
{
  Frame f;
  f.id = id;
  f.dlc = static_cast<uint8_t>(b.size());
  std::copy(b.begin(), b.end(), f.data.begin());
  return f;
}
}  // namespace

/** @brief Read-encoder request: [31 crc], crc = 0x01 + 0x31. */
TEST(MksProtocol, SimpleRequest)
{
  const auto f = make_frame(1, kReadEncoder);
  EXPECT_EQ(f.id, 1u);
  EXPECT_EQ(bytes(f), (std::vector<uint8_t>{0x31, 0x32}));
}

/** @brief Enable: [F3 01 crc]. */
TEST(MksProtocol, Enable)
{
  EXPECT_EQ(bytes(encode_enable(1, true)), (std::vector<uint8_t>{0xF3, 0x01, 0xF5}));
  EXPECT_EQ(bytes(encode_enable(1, false)), (std::vector<uint8_t>{0xF3, 0x00, 0xF4}));
}

/** @brief Manual example: id 1, CCW, 320 RPM, acc 2 -> 01 F6 01 40 02 3A. */
TEST(MksProtocol, SpeedManualExample)
{
  EXPECT_EQ(bytes(encode_speed(1, 320.0, 2)), (std::vector<uint8_t>{0xF6, 0x01, 0x40, 0x02, 0x3A}));
}

/** @brief Negative speed sets the direction bit (CW); speed is clamped to 3000 RPM. */
TEST(MksProtocol, SpeedDirectionAndClamp)
{
  const auto neg = encode_speed(1, -320.0, 2);
  EXPECT_EQ(neg.data[1], 0x81);
  EXPECT_EQ(neg.data[2], 0x40);
  const auto big = encode_speed(1, 1e6, 0);
  EXPECT_EQ((big.data[1] & 0x0F) << 8 | big.data[2], kMaxRpm);
  const auto nan = encode_speed(1, std::nan(""), 0);
  EXPECT_EQ(nan.data[1], 0x00);
  EXPECT_EQ(nan.data[2], 0x00);
}

/** @brief Absolute axis: 600 RPM, acc 2, axis 0x4000 (one motor turn). */
TEST(MksProtocol, AbsolutePosition)
{
  const auto f = encode_absolute_position(1, 0x4000, 600.0, 2);
  EXPECT_EQ(bytes(f),
            (std::vector<uint8_t>{0xF5, 0x02, 0x58, 0x02, 0x00, 0x40, 0x00, 0x92}));
  EXPECT_TRUE(checksum_ok(f));
}

/** @brief Absolute axis saturates to the signed 24-bit range. */
TEST(MksProtocol, AbsolutePositionSaturates)
{
  const auto f = encode_absolute_position(1, -100000000, 100.0, 0);
  EXPECT_EQ(f.data[4], 0x80);
  EXPECT_EQ(f.data[5], 0x00);
  EXPECT_EQ(f.data[6], 0x00);
}

/** @brief Encoder reply: int48 big-endian, positive and negative. */
TEST(MksProtocol, DecodeEncoder)
{
  auto pos = rx(1, {0x31, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00});
  pos.data[7] = checksum(1, pos.data.data(), 7);
  EXPECT_EQ(decode_encoder(pos).value(), 16384);

  auto neg = rx(1, {0x31, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00, 0x00});
  neg.data[7] = checksum(1, neg.data.data(), 7);
  EXPECT_EQ(decode_encoder(neg).value(), -16384);
}

/** @brief Frames with a wrong checksum, wrong length or wrong command are rejected. */
TEST(MksProtocol, RejectsBadFrames)
{
  auto f = rx(1, {0x31, 0, 0, 0, 0, 0x40, 0, 0x00});
  EXPECT_FALSE(decode_encoder(f).has_value());  // bad checksum
  f.data[7] = checksum(1, f.data.data(), 7);
  EXPECT_TRUE(decode_encoder(f).has_value());
  f.dlc = 7;
  EXPECT_FALSE(decode_encoder(f).has_value());  // wrong length
  EXPECT_FALSE(decode_speed(rx(1, {0x31, 0, 0, 0x32})).has_value());  // wrong command
}

/** @brief Speed reply: int16 RPM, signed. */
TEST(MksProtocol, DecodeSpeed)
{
  auto f = rx(2, {0x32, 0xFF, 0x9C, 0x00});
  f.data[3] = checksum(2, f.data.data(), 3);
  EXPECT_EQ(decode_speed(f).value(), -100);
}

/** @brief Status reply of a speed command. */
TEST(MksProtocol, DecodeStatus)
{
  auto f = rx(1, {0xF6, 0x01, 0x00});
  f.data[2] = checksum(1, f.data.data(), 2);
  EXPECT_EQ(decode_status(f, kSpeed).value(), 1);
  EXPECT_FALSE(decode_status(f, kEnable).has_value());
}
