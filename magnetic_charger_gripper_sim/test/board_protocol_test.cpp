// The simulated board's side of protocol v2 (board_protocol.hpp), against the
// protocol's known-good byte vectors (PROTOCOL.md).

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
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
  const std::array<uint8_t, 15> expected{0xFA, 0x02, 0x2A, 0x09, 0x29, 0x01, 0x38, 0x01, 0x02, 0x01, 0x08, 0x48, 0x03,
    0x70, 0xFC};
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

TEST(BoardProtocol, FramesAreDataAndAckedAndSingleBytesAreCommands)
{
  p::Parameters parameters;
  p::CommandParser parser(parameters);
  // A get frame holds 0x00 bytes: data, never OPEN commands.
  auto out = FeedAll(parser, Command(p::kOpGet, 3, 0), 0.0);
  for (const auto & o : out) {
    EXPECT_FALSE(o.command.has_value());
  }
  ASSERT_TRUE(out.back().ack.has_value());
  EXPECT_EQ(*out.back().ack, p::EncodeAck(p::kOpGet, 3, 50, p::kAckOk));
  out = FeedAll(parser, Command(p::kOpSet, 3, 80), 0.01);
  EXPECT_EQ(*out.back().ack, p::EncodeAck(p::kOpSet, 3, 80, p::kAckOk));
  EXPECT_EQ(parameters.Get(3), 80);
  // Outside a frame: open, 'o', close; anything else is ignored.
  EXPECT_EQ(parser.Feed(0x00, 0.02).command, std::optional<uint8_t>(0x00));
  EXPECT_EQ(parser.Feed('o', 0.02).command, std::optional<uint8_t>('o'));
  EXPECT_EQ(parser.Feed(0x01, 0.02).command, std::optional<uint8_t>(0x01));
  EXPECT_FALSE(parser.Feed('1', 0.02).command.has_value());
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
  frame[6] = 0x00;  // wrong end byte (and a would-be OPEN)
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
