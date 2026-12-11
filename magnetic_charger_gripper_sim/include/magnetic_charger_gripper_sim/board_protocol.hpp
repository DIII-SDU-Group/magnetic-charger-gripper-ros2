// The board's side of serial protocol 2.1 (PROTOCOL.md), for the simulated
// board: status and ack frames, the runtime parameters and their rules, and
// the receive state machine for the two-byte open and close commands and the
// command frames. No ROS.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>

namespace magnetic_charger_gripper_sim::protocol
{

// Status frame byte 1: major version in the high nibble, minor in the low
// nibble (0x21 = protocol 2.1; firmware 2.0 sent 0x02).
constexpr uint8_t kProtocolVersion = 0x21;
constexpr uint8_t kStatusStart = 0xFA;
constexpr uint8_t kStatusEnd = 0xFC;
constexpr std::size_t kStatusFrameLength = 15;
constexpr uint8_t kAckStart = 0xF8;
constexpr uint8_t kAckEnd = 0xFC;
constexpr std::size_t kAckFrameLength = 8;
constexpr uint8_t kCommandStart = 0xFB;
constexpr uint8_t kCommandEnd = 0xFD;
constexpr std::size_t kCommandFrameLength = 7;
constexpr uint8_t kOpSet = 1;
constexpr uint8_t kOpGet = 2;
constexpr uint8_t kAckOk = 0;
constexpr uint8_t kAckOutOfRange = 1;
constexpr uint8_t kAckBadChecksum = 2;
constexpr uint8_t kAckUnknown = 3;
constexpr uint8_t kAckMalformed = 4;
constexpr uint8_t kFlagPoHigh = 0x01;
constexpr uint8_t kFlagDefaultsInEffect = 0x02;
// Two-byte commands, back to back outside a command frame; no single byte is
// a command. The second byte must follow within kCommandPairTimeoutS.
constexpr uint8_t kOpenFirst = 0xA5;
constexpr uint8_t kOpenSecond = 0x5A;
constexpr uint8_t kCloseFirst = 0xC3;
constexpr uint8_t kCloseSecond = 0x3C;
constexpr double kCommandPairTimeoutS = 0.1;
// A partial command frame is dropped (with a malformed ack) after this long
// without a byte.
constexpr double kCommandFrameTimeoutS = 0.1;

constexpr uint8_t kThresholdHigh = 1;
constexpr uint8_t kThresholdLow = 2;
constexpr uint8_t kChargerPowerThreshold = 3;

inline uint8_t Xor(const uint8_t * data, std::size_t length)
{
  uint8_t checksum = 0;
  for (std::size_t i = 0; i < length; ++i) {
    checksum ^= data[i];
  }
  return checksum;
}

struct StatusData
{
  uint8_t counter{0};
  uint16_t battery_voltage_x100{0};
  uint16_t charging_power_x10{0};
  uint8_t charger_status{0};
  uint8_t operating_mode{0};
  uint8_t gripper_status{0};
  uint16_t sensed_current_raw{0};
  uint8_t flags{0};
};

inline std::array<uint8_t, kStatusFrameLength> EncodeStatus(const StatusData & data)
{
  std::array<uint8_t, kStatusFrameLength> out{};
  out[0] = kStatusStart;
  out[1] = kProtocolVersion;
  out[2] = data.counter;
  out[3] = static_cast<uint8_t>(data.battery_voltage_x100 >> 8);
  out[4] = static_cast<uint8_t>(data.battery_voltage_x100 & 0xFF);
  out[5] = static_cast<uint8_t>(data.charging_power_x10 >> 8);
  out[6] = static_cast<uint8_t>(data.charging_power_x10 & 0xFF);
  out[7] = data.charger_status;
  out[8] = data.operating_mode;
  out[9] = data.gripper_status;
  out[10] = static_cast<uint8_t>(data.sensed_current_raw >> 8);
  out[11] = static_cast<uint8_t>(data.sensed_current_raw & 0xFF);
  out[12] = data.flags;
  out[13] = Xor(&out[1], 12);
  out[14] = kStatusEnd;
  return out;
}

inline std::array<uint8_t, kAckFrameLength> EncodeAck(uint8_t op, uint8_t id, int16_t value, uint8_t status)
{
  const auto raw = static_cast<uint16_t>(value);
  std::array<uint8_t, kAckFrameLength> out{};
  out[0] = kAckStart;
  out[1] = op;
  out[2] = id;
  out[3] = static_cast<uint8_t>(raw >> 8);
  out[4] = static_cast<uint8_t>(raw & 0xFF);
  out[5] = status;
  out[6] = Xor(&out[1], 5);
  out[7] = kAckEnd;
  return out;
}

// The runtime parameters: RAM only, the defaults at every power-on.
class Parameters
{
public:
  struct Range
  {
    int16_t minimum;
    int16_t maximum;
    int16_t default_value;
  };

  static const std::map<uint8_t, Range> & Ranges()
  {
    static const std::map<uint8_t, Range> ranges{
      {kThresholdHigh, {1948, 4095, 2120}},
      {kThresholdLow, {0, 2148, 2000}},
      {kChargerPowerThreshold, {10, 1000, 50}},
    };
    return ranges;
  }

  Parameters()
  {
    for (const auto & [id, range] : Ranges()) {
      values_[id] = range.default_value;
    }
  }

  bool defaults_in_effect() const {return defaults_in_effect_;}

  // The value in force; 0 for an unknown id.
  int16_t Get(uint8_t id) const
  {
    const auto it = values_.find(id);
    return it == values_.end() ? 0 : it->second;
  }

  // Applies the value, or leaves everything unchanged and returns why.
  uint8_t Set(uint8_t id, int16_t value)
  {
    const auto it = Ranges().find(id);
    if (it == Ranges().end()) {
      return kAckUnknown;
    }
    if (value < it->second.minimum || value > it->second.maximum) {
      return kAckOutOfRange;
    }
    if (id == kThresholdHigh && values_[kThresholdLow] > value) {
      return kAckOutOfRange;  // LOW <= HIGH
    }
    if (id == kThresholdLow && value > values_[kThresholdHigh]) {
      return kAckOutOfRange;
    }
    values_[id] = value;
    defaults_in_effect_ = false;
    return kAckOk;
  }

private:
  std::map<uint8_t, int16_t> values_;
  bool defaults_in_effect_{true};
};

enum class Command : uint8_t { kOpen, kClose };

// The receive state machine: feed every received byte; poll the timeouts.
class CommandParser
{
public:
  struct Output
  {
    std::optional<Command> command;  // a two-byte open or close outside a frame
    std::optional<std::array<uint8_t, kAckFrameLength>> ack;
  };

  explicit CommandParser(Parameters & parameters)
  : parameters_(parameters) {}

  bool in_frame() const {return length_ > 0;}
  bool pair_pending() const {return pending_ != 0;}

  Output Poll(double now)
  {
    Output out;
    if (length_ > 0 && now - last_byte_time_ > kCommandFrameTimeoutS) {
      out.ack = AckPartial(kAckMalformed);
    }
    if (pending_ != 0 && now - pending_time_ > kCommandPairTimeoutS) {
      pending_ = 0;  // the second byte did not follow
    }
    return out;
  }

  Output Feed(uint8_t byte, double now)
  {
    Output out = Poll(now);
    if (length_ == 0) {
      Idle(byte, now, out);
      return out;
    }
    last_byte_time_ = now;
    if (length_ < kCommandFrameLength - 1) {
      buffer_[length_++] = byte;  // any value is data
      return out;
    }
    if (byte != kCommandEnd) {
      out.ack = AckPartial(kAckMalformed);
      // The frame lost a byte: its seventh byte is what was sent next.
      Idle(byte, now, out);
      return out;
    }
    buffer_[length_++] = byte;
    out.ack = Finish();
    return out;
  }

private:
  // A byte outside a frame: a frame start, a pair's first or second byte, or
  // ignored.
  void Idle(uint8_t byte, double now, Output & out)
  {
    if (pending_ != 0) {
      const uint8_t first = pending_;
      pending_ = 0;
      if (first == kOpenFirst && byte == kOpenSecond) {
        out.command = Command::kOpen;
        return;
      }
      if (first == kCloseFirst && byte == kCloseSecond) {
        out.command = Command::kClose;
        return;
      }
      // Not the second byte: the byte is parsed on its own.
    }
    if (byte == kCommandStart) {
      Start(byte, now);
    } else if (byte == kOpenFirst || byte == kCloseFirst) {
      pending_ = byte;
      pending_time_ = now;
    }
  }

  void Start(uint8_t byte, double now)
  {
    pending_ = 0;
    buffer_[0] = byte;
    length_ = 1;
    last_byte_time_ = now;
  }

  std::array<uint8_t, kAckFrameLength> AckPartial(uint8_t status)
  {
    const uint8_t op = length_ > 1 ? buffer_[1] : 0;
    const uint8_t id = length_ > 2 ? buffer_[2] : 0;
    length_ = 0;
    return EncodeAck(op, id, parameters_.Get(id), status);
  }

  std::array<uint8_t, kAckFrameLength> Finish()
  {
    const uint8_t op = buffer_[1];
    const uint8_t id = buffer_[2];
    const auto value = static_cast<int16_t>(static_cast<uint16_t>((buffer_[3] << 8) | buffer_[4]));
    uint8_t status;
    if (Xor(&buffer_[1], 4) != buffer_[5]) {
      status = kAckBadChecksum;
    } else if ((op != kOpSet && op != kOpGet) || Parameters::Ranges().count(id) == 0) {
      status = kAckUnknown;
    } else if (op == kOpSet) {
      status = parameters_.Set(id, value);
    } else {
      status = kAckOk;
    }
    length_ = 0;
    return EncodeAck(op, id, parameters_.Get(id), status);
  }

  Parameters & parameters_;
  std::array<uint8_t, kCommandFrameLength> buffer_{};
  std::size_t length_{0};
  double last_byte_time_{0.0};
  uint8_t pending_{0};  // a pair's first byte, 0 when none
  double pending_time_{0.0};
};

}  // namespace magnetic_charger_gripper_sim::protocol
