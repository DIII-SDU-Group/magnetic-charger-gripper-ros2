// The board's side of serial protocol v2 (PROTOCOL.md), for the simulated
// board: status and ack frames, the runtime parameters and their rules, and
// the receive state machine for command bytes and command frames. No ROS.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>

namespace magnetic_charger_gripper_sim::protocol
{

constexpr uint8_t kProtocolVersion = 2;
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
constexpr uint8_t kOpenByte = 0x00;
constexpr uint8_t kOpenChar = 'o';
constexpr uint8_t kCloseByte = 0x01;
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

// The receive state machine: feed every received byte; poll the timeout.
class CommandParser
{
public:
  struct Output
  {
    std::optional<uint8_t> command;  // an open or close byte outside a frame
    std::optional<std::array<uint8_t, kAckFrameLength>> ack;
  };

  explicit CommandParser(Parameters & parameters)
  : parameters_(parameters) {}

  bool in_frame() const {return length_ > 0;}

  Output Poll(double now)
  {
    Output out;
    if (length_ > 0 && now - last_byte_time_ > kCommandFrameTimeoutS) {
      out.ack = AckPartial(kAckMalformed);
    }
    return out;
  }

  Output Feed(uint8_t byte, double now)
  {
    Output out = Poll(now);
    if (length_ == 0) {
      if (byte == kCommandStart) {
        Start(byte, now);
      } else if (byte == kOpenByte || byte == kOpenChar || byte == kCloseByte) {
        out.command = byte;
      }
      return out;  // every other byte is ignored
    }
    last_byte_time_ = now;
    if (length_ < kCommandFrameLength - 1) {
      buffer_[length_++] = byte;  // any value is data
      return out;
    }
    if (byte != kCommandEnd) {
      out.ack = AckPartial(kAckMalformed);
      if (byte == kCommandStart) {
        Start(byte, now);  // most likely the next frame
      }
      return out;
    }
    buffer_[length_++] = byte;
    out.ack = Finish();
    return out;
  }

private:
  void Start(uint8_t byte, double now)
  {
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
};

}  // namespace magnetic_charger_gripper_sim::protocol
