// The simulated board's side of protocol 2.1 (board_protocol.hpp), against the
// protocol's known-good byte vectors (PROTOCOL.md), and fuzz tests showing that
// no stray byte, command frame, frame prefix or frame with lost bytes forms an
// open or close command.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <random>
#include <vector>

#include <magnetic_charger_gripper_sim/board_protocol.hpp>

namespace p = magnetic_charger_gripper_sim::protocol;

namespace
{

std::vector<p::CommandParser::Output> FeedAll(p::CommandParser & parser, const std::vector<uint8_t> & bytes, double now)
{
  std::vector<p::CommandParser::Output> out;
  for (const auto byte : bytes) {
    out.push_back(parser.Feed(byte, now));
  }
  return out;
}

std::vector<uint8_t> Command(uint8_t op, uint8_t id, int16_t value)
{
  const auto raw = static_cast<uint16_t>(value);
  std::vector<uint8_t> frame{p::kCommandStart, op, id, static_cast<uint8_t>(raw >> 8), static_cast<uint8_t>(raw & 0xFF)};
  frame.push_back(p::Xor(&frame[1], 4));
  frame.push_back(p::kCommandEnd);
  return frame;
}

// The commands that came out of feeding bytes.
std::vector<p::Command> Commands(p::CommandParser & parser, const std::vector<uint8_t> & bytes, double now)
{
  std::vector<p::Command> commands;
  for (const auto & o : FeedAll(parser, bytes, now)) {
    if (o.command) {
      commands.push_back(*o.command);
    }
  }
  return commands;
}

const std::vector<uint8_t> kOpen{0xA5, 0x5A};
const std::vector<uint8_t> kClose{0xC3, 0x3C};

}  // namespace

TEST(BoardProtocol, StatusAndAckVectors)
{
  p::StatusData data;
  data.counter = 0x2A;
  data.battery_voltage_x100 = 2345;
  data.charging_power_x10 = 312;
  data.charger_status = 1;
  data.operating_mode = 2;
  data.gripper_status = 1;
  data.sensed_current_raw = 2120;
  data.flags = 0x03;
  const std::array<uint8_t, 15> expected{0xFA, 0x21, 0x2A, 0x09, 0x29, 0x01, 0x38, 0x01, 0x02, 0x01, 0x08, 0x48, 0x03,
    0x53, 0xFC};
  EXPECT_EQ(p::EncodeStatus(data), expected);
  const std::array<uint8_t, 8> ack{0xF8, 0x02, 0x01, 0x08, 0x48, 0x00, 0x43, 0xFC};
  EXPECT_EQ(p::EncodeAck(p::kOpGet, 1, 2120, p::kAckOk), ack);
  EXPECT_EQ(Command(p::kOpSet, 1, 2200), (std::vector<uint8_t>{0xFB, 0x01, 0x01, 0x08, 0x98, 0x90, 0xFD}));
}

TEST(BoardProtocol, ParameterRules)
{
  p::Parameters parameters;
  EXPECT_TRUE(parameters.defaults_in_effect());
  EXPECT_EQ(parameters.Set(p::kThresholdHigh, 1947), p::kAckOutOfRange);
  EXPECT_EQ(parameters.Set(p::kThresholdLow, 2149), p::kAckOutOfRange);
  EXPECT_EQ(parameters.Set(p::kChargerPowerThreshold, 9), p::kAckOutOfRange);
  EXPECT_EQ(parameters.Set(4, 100), p::kAckUnknown);
  EXPECT_EQ(parameters.Set(p::kThresholdHigh, 1990), p::kAckOutOfRange);  // below LOW 2000
  EXPECT_TRUE(parameters.defaults_in_effect());
  EXPECT_EQ(parameters.Set(p::kThresholdLow, 1950), p::kAckOk);
  EXPECT_EQ(parameters.Set(p::kThresholdHigh, 1960), p::kAckOk);
  EXPECT_EQ(parameters.Set(p::kThresholdLow, 1960), p::kAckOk);  // LOW == HIGH
  EXPECT_FALSE(parameters.defaults_in_effect());
}

TEST(BoardProtocol, FramesAreDataAndAckedAndOnlyPairsAreCommands)
{
  p::Parameters parameters;
  p::CommandParser parser(parameters);
  // A get frame holds 0x00 bytes: data, never commands.
  auto out = FeedAll(parser, Command(p::kOpGet, 3, 0), 0.0);
  for (const auto & o : out) {
    EXPECT_FALSE(o.command.has_value());
  }
  ASSERT_TRUE(out.back().ack.has_value());
  EXPECT_EQ(*out.back().ack, p::EncodeAck(p::kOpGet, 3, 50, p::kAckOk));
  out = FeedAll(parser, Command(p::kOpSet, 3, 80), 0.01);
  EXPECT_EQ(*out.back().ack, p::EncodeAck(p::kOpSet, 3, 80, p::kAckOk));
  EXPECT_EQ(parameters.Get(3), 80);
  // Outside a frame: A5 5A opens, C3 3C closes.
  EXPECT_EQ(Commands(parser, kOpen, 0.02), std::vector<p::Command>{p::Command::kOpen});
  EXPECT_EQ(Commands(parser, kClose, 0.02), std::vector<p::Command>{p::Command::kClose});
  // Protocol 2.0's single bytes, and every other single byte, are nothing.
  EXPECT_TRUE(Commands(parser, {0x00, 'o', 0x01, '1', 'c'}, 0.02).empty());
  // A lone first byte followed by another pair: the pair counts.
  EXPECT_EQ(Commands(parser, {0xA5, 0xC3, 0x3C}, 0.02), std::vector<p::Command>{p::Command::kClose});
  // Mixed or reversed halves are nothing.
  EXPECT_TRUE(Commands(parser, {0xA5, 0x3C, 0xC3, 0x5A, 0x5A, 0xA5, 0x3C, 0xC3, 0x00}, 0.02).empty());
}

TEST(BoardProtocol, EveryByteAndEveryByteTwoByteSequence)
{
  for (int a = 0; a < 256; ++a) {
    p::Parameters parameters;
    p::CommandParser parser(parameters);
    EXPECT_TRUE(Commands(parser, std::vector<uint8_t>(8, static_cast<uint8_t>(a)), 0.0).empty()) << a;
    for (int b = 0; b < 256; ++b) {
      p::Parameters fresh;
      p::CommandParser pair(fresh);
      const auto commands = Commands(pair, {static_cast<uint8_t>(a), static_cast<uint8_t>(b)}, 0.0);
      if (a == 0xA5 && b == 0x5A) {
        EXPECT_EQ(commands, std::vector<p::Command>{p::Command::kOpen});
      } else if (a == 0xC3 && b == 0x3C) {
        EXPECT_EQ(commands, std::vector<p::Command>{p::Command::kClose});
      } else {
        EXPECT_TRUE(commands.empty()) << a << " " << b;
      }
    }
  }
}

TEST(BoardProtocol, ThePairsSecondByteMustFollowWithin100Ms)
{
  p::Parameters parameters;
  p::CommandParser parser(parameters);
  parser.Feed(0xA5, 1.0);
  EXPECT_TRUE(parser.pair_pending());
  EXPECT_TRUE(Commands(parser, {0x5A}, 1.15).empty());
  parser.Feed(0xC3, 2.0);
  parser.Poll(2.2);
  EXPECT_FALSE(parser.pair_pending());
  EXPECT_TRUE(Commands(parser, {0x3C}, 2.2).empty());
  parser.Feed(0xC3, 3.0);
  EXPECT_EQ(Commands(parser, {0x3C}, 3.05), std::vector<p::Command>{p::Command::kClose});
  // A frame start between the two bytes cancels the pair; the frame is acked.
  auto bytes = kOpen;
  const auto get = Command(p::kOpGet, 1, 0);
  bytes.insert(bytes.begin() + 1, get.begin(), get.end());
  const auto out = FeedAll(parser, bytes, 4.0);
  for (const auto & o : out) {
    EXPECT_FALSE(o.command.has_value());
  }
  EXPECT_EQ(*out[7].ack, p::EncodeAck(p::kOpGet, 1, 2120, p::kAckOk));
}

TEST(BoardProtocol, NoFrameWithLostBytesFormsACommand)
{
  // Every set and get frame with a value 0..4095 (every parameter range lies
  // in it), with every subset of its bytes kept: the whole frame, every
  // prefix, the frame without its 0xFB, and every other loss pattern.
  long commands = 0;
  for (uint8_t op : {p::kOpSet, p::kOpGet}) {
    for (uint8_t id = 1; id <= 3; ++id) {
      for (int value = 0; value <= 4095; ++value) {
        const auto frame = Command(op, id, static_cast<int16_t>(value));
        for (int keep = 1; keep < (1 << p::kCommandFrameLength); ++keep) {
          p::Parameters parameters;
          p::CommandParser parser(parameters);
          for (std::size_t i = 0; i < p::kCommandFrameLength; ++i) {
            if ((keep & (1 << i)) && parser.Feed(frame[i], 0.0).command) {
              ++commands;
            }
          }
        }
      }
    }
  }
  EXPECT_EQ(commands, 0);
}

TEST(BoardProtocol, NoStreamOfFramesWithLostBytesFormsACommand)
{
  // Back-to-back random frames, each byte lost with probability 1/4 but never
  // more than 4 in a row (a command needs at least 5 lost in a row across a
  // frame boundary): never a command, and a frame afterwards is acked.
  std::mt19937 random(12345);
  p::Parameters parameters;
  p::CommandParser parser(parameters);
  int run = 0;
  for (int k = 0; k < 100000; ++k) {
    const uint8_t op = (random() & 1) ? p::kOpSet : p::kOpGet;
    const auto frame = Command(op, static_cast<uint8_t>(1 + random() % 3),
      op == p::kOpGet ? 0 : static_cast<int16_t>(random() % 4096));
    for (const auto byte : frame) {
      if (run < 4 && random() % 4 == 0) {
        ++run;
        continue;
      }
      run = 0;
      ASSERT_FALSE(parser.Feed(byte, 0.0).command.has_value()) << "frame " << k;
    }
  }
  parser.Poll(1.0);
  const auto out = FeedAll(parser, Command(p::kOpGet, 2, 0), 1.0);
  ASSERT_TRUE(out.back().ack.has_value());
  EXPECT_EQ((*out.back().ack)[5], p::kAckOk);
}

TEST(BoardProtocol, AFrameThatLostAByteDoesNotSwallowTheNextCommand)
{
  p::Parameters parameters;
  p::CommandParser parser(parameters);
  auto bytes = Command(p::kOpSet, 1, 2200);
  bytes.erase(bytes.begin() + 3);  // the value's high byte is lost
  bytes.insert(bytes.end(), kOpen.begin(), kOpen.end());
  const auto out = FeedAll(parser, bytes, 0.0);
  EXPECT_EQ(*out[6].ack, p::EncodeAck(p::kOpSet, 1, 2120, p::kAckMalformed));
  EXPECT_TRUE(out.back().command.has_value());
  EXPECT_EQ(*out.back().command, p::Command::kOpen);
}

TEST(BoardProtocol, BadChecksumWrongEndAndTimeoutAreAcked)
{
  p::Parameters parameters;
  p::CommandParser parser(parameters);
  auto frame = Command(p::kOpSet, 1, 2200);
  frame[5] ^= 0x01;
  auto out = FeedAll(parser, frame, 0.0);
  EXPECT_EQ(*out.back().ack, p::EncodeAck(p::kOpSet, 1, 2120, p::kAckBadChecksum));
  frame = Command(p::kOpSet, 1, 2200);
  frame[6] = 0x00;  // wrong end byte (a protocol 2.0 OPEN)
  out = FeedAll(parser, frame, 0.1);
  EXPECT_EQ(*out.back().ack, p::EncodeAck(p::kOpSet, 1, 2120, p::kAckMalformed));
  EXPECT_FALSE(out.back().command.has_value());
  // A partial frame times out after 100 ms with a malformed ack.
  FeedAll(parser, {p::kCommandStart, p::kOpSet, 1}, 1.0);
  EXPECT_TRUE(parser.in_frame());
  const auto timeout = parser.Poll(1.2);
  ASSERT_TRUE(timeout.ack.has_value());
  EXPECT_EQ(*timeout.ack, p::EncodeAck(p::kOpSet, 1, 2120, p::kAckMalformed));
  EXPECT_FALSE(parser.in_frame());
}
