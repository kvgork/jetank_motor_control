// Pure tests for parse_status_frame (echo rejection / frame sync, no I/O).

#include <cstdint>
#include <vector>

#include "gtest/gtest.h"

#include "jetank_motor_control/feetech_bus.hpp"

using jetank_motor_control::FeetechBus;
using jetank_motor_control::parse_status_frame;
using Bytes = std::vector<uint8_t>;

namespace
{
uint8_t checksum(const Bytes & f)  // over ID..last param (bytes 2..n-2)
{
  uint32_t sum = 0;
  for (size_t i = 2; i + 1 < f.size(); ++i) {
    sum += f[i];
  }
  return static_cast<uint8_t>(~sum & 0xFF);
}

Bytes frame(uint8_t id, uint8_t b4, const Bytes & params)
{
  Bytes f = {0xFF, 0xFF, id, static_cast<uint8_t>(params.size() + 2), b4};
  f.insert(f.end(), params.begin(), params.end());
  f.push_back(0);
  f.back() = checksum(f);
  return f;
}

Bytes cat(std::initializer_list<Bytes> parts)
{
  Bytes out;
  for (const auto & p : parts) {
    out.insert(out.end(), p.begin(), p.end());
  }
  return out;
}

bool parse(
  const Bytes & buf, const Bytes & tx, uint8_t id, size_t plen, Bytes & params,
  uint8_t * err = nullptr)
{
  return parse_status_frame(buf.data(), buf.size(), tx, id, plen, params, err);
}

const Bytes kPingTx = frame(3, 0x01, {});                       // PING id 3
const Bytes kReadTx = frame(3, 0x02, {56, 2});                  // READ pos, 2 bytes
}  // namespace

TEST(FeetechParse, PingEchoAtOffsetZeroIsNotAReply)
{
  Bytes p;
  EXPECT_FALSE(parse(kPingTx, kPingTx, 3, 0, p));
}

TEST(FeetechParse, PingEchoAfterOneJunkByteIsNotAReply)
{
  Bytes p;
  EXPECT_FALSE(parse(cat({{0x00}, kPingTx}), kPingTx, 3, 0, p));
}

TEST(FeetechParse, TwoByteReadEchoAtZeroAndAfterJunkIsNotAReply)
{
  Bytes p;
  EXPECT_FALSE(parse(kReadTx, kReadTx, 3, 2, p));
  EXPECT_FALSE(parse(cat({{0x7F}, kReadTx}), kReadTx, 3, 2, p));
}

TEST(FeetechParse, EchoThenRealReplyReturnsTheReply)
{
  Bytes p;
  uint8_t err = 0xAA;
  const Bytes reply = frame(3, 0x00, {0x01, 0x80});
  EXPECT_TRUE(parse(cat({kReadTx, reply}), kReadTx, 3, 2, p, &err));
  EXPECT_EQ(p, (Bytes{0x01, 0x80}));
  EXPECT_EQ(err, 0);
}

TEST(FeetechParse, JunkPrefixThenEchoThenRealReply)
{
  Bytes p;
  const Bytes reply = frame(3, 0x00, {0x02, 0x00});
  EXPECT_TRUE(parse(cat({{0x00, 0xFF}, kReadTx, reply}), kReadTx, 3, 2, p));
  EXPECT_EQ(p, (Bytes{0x02, 0x00}));
}

TEST(FeetechParse, JunkPrefixThenRealReplyNoEcho)
{
  Bytes p;
  const Bytes reply = frame(3, 0x00, {});
  EXPECT_TRUE(parse(cat({{0x12, 0xFF, 0x55}, reply}), kPingTx, 3, 0, p));
  EXPECT_TRUE(p.empty());
}

TEST(FeetechParse, BadChecksumRejected)
{
  Bytes p;
  Bytes reply = frame(3, 0x00, {0x01, 0x80});
  reply.back() ^= 0x01;
  EXPECT_FALSE(parse(reply, kReadTx, 3, 2, p));
}

TEST(FeetechParse, WrongIdRejected)
{
  Bytes p;
  EXPECT_FALSE(parse(frame(4, 0x00, {0x01, 0x80}), kReadTx, 3, 2, p));
}

TEST(FeetechParse, WrongLengthRejected)
{
  Bytes p;
  EXPECT_FALSE(parse(frame(3, 0x00, {0x01}), kReadTx, 3, 2, p));
}

TEST(FeetechParse, ErrByteIsCaptured)
{
  Bytes p;
  uint8_t err = 0;
  EXPECT_TRUE(parse(frame(3, 0x20, {0x01, 0x80}), kReadTx, 3, 2, p, &err));
  EXPECT_EQ(err, 0x20);
}

TEST(FeetechParse, PartialFrameNotYetAReply)
{
  Bytes p;
  Bytes reply = frame(3, 0x00, {0x01, 0x80});
  reply.pop_back();
  EXPECT_FALSE(parse(reply, kReadTx, 3, 2, p));
}

TEST(FeetechParse, EchoLookAlikeDecodesToOutOfRangePosition)
{
  // The one legitimate-looking collision: a reply byte-identical to the READ
  // instruction decodes to 0x3802 = 14338, which the bus layer must treat as
  // a miss (> POSITION_MAX). The parser rejects it as an echo already.
  Bytes p;
  EXPECT_FALSE(parse(kReadTx, kReadTx, 3, 2, p));
  const uint16_t decoded = static_cast<uint16_t>((kReadTx[5] << 8) | kReadTx[6]);
  EXPECT_EQ(decoded, 14338);
  EXPECT_GT(decoded, FeetechBus::POSITION_MAX);
}

TEST(FeetechParse, RealReplyWithPositionAboveMaxIsStillParsedAsFrame)
{
  // Range policy lives in read_present_position, not in the frame parser.
  Bytes p;
  EXPECT_TRUE(parse(frame(3, 0x00, {0x28, 0x00}), kReadTx, 3, 2, p));
  EXPECT_GT(static_cast<uint16_t>((p[0] << 8) | p[1]), FeetechBus::POSITION_MAX);
}

TEST(GoalSpeedBytes, GoalTimeZeroThenSpeedBigEndian)
{
  const auto b = jetank_motor_control::goal_speed_bytes(200);
  EXPECT_EQ(b[0], 0);
  EXPECT_EQ(b[1], 0);
  EXPECT_EQ(b[2], 0x00);
  EXPECT_EQ(b[3], 0xC8);
  const auto c = jetank_motor_control::goal_speed_bytes(0x0123);
  EXPECT_EQ(c[2], 0x01);
  EXPECT_EQ(c[3], 0x23);
}
