// The simulated magnetic charger/gripper board (README.md, "Simulated board").
//
// It speaks protocol 2.1 (PROTOCOL.md) on a pseudo-terminal, so the real
// driver (magnetic_charger_gripper) runs against it unchanged: the driver
// opens the link `serial_link` (a symlink to the pseudo-terminal) as its
// serial port. The board:
// - sends a 15-byte status frame at `status_publish_rate_hz` (1 Hz) while
//   the Gazebo latch state is fresh: the gripper CLOSED while the Gazebo latch
//   holds a conductor, the charging model's power and charger status, PX4's
//   simulated battery voltage, a sensed core current, the P&O phase and
//   "defaults in effect";
// - takes the two-byte commands (A5 5A open, C3 3C close) and the parameter
//   command frames as the firmware does, and acks every frame; single bytes
//   are never commands;
// - drives the Gazebo latch over gz-transport (`armed`, `open`) and feeds
//   PX4's simulated battery charge input;
// - can fake a false cable latch (`fault_false_latch`, false_latch_fault.hpp).
// The board starts as a powered-on board: frame counter 0, defaults in force.

#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/sim_battery_charge.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <magnetic_charger_gripper_sim/board_protocol.hpp>
#include <magnetic_charger_gripper_sim/false_latch_fault.hpp>

namespace magnetic_charger_gripper_sim
{

namespace
{

double Clamp(const double value, const double lo, const double hi)
{
  return std::max(lo, std::min(value, hi));
}

double MonotonicSeconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

namespace p = magnetic_charger_gripper_sim::protocol;

constexpr uint8_t kGripperOpen = 0;
constexpr uint8_t kGripperClosed = 1;
constexpr uint8_t kChargerDisabled = 0;
constexpr uint8_t kChargerCharging = 1;
constexpr uint8_t kChargerFullyCharged = 2;
constexpr uint8_t kModeOpen = 0;
constexpr uint8_t kMode1 = 1;
constexpr uint16_t kAdcMidScale = 2048;
// After an OPEN the Gazebo latch may still report the latch this long.
constexpr double kOpenSettleS = 1.0;

}  // namespace

class SimChargerGripperBoard : public rclcpp::Node
{
public:
  SimChargerGripperBoard()
  : rclcpp::Node("sim_board", "/payload/charger_gripper")
  {
    // The real board reports about once per second; the simulation (gripper
    // state, charging power and PX4's charge input, which PX4 drops after
    // SIM_BAT_CHG_TOUT = 1 s) runs faster.
    this->declare_parameter<std::string>("serial_link", "/tmp/magnetic_charger_gripper_sim/board");
    this->declare_parameter<double>("status_publish_rate_hz", 1.0);
    this->declare_parameter<double>("sim_update_rate_hz", 50.0);
    this->declare_parameter<std::string>("px4_battery_status_topic", "/fmu/out/battery_status");
    this->declare_parameter<std::string>("px4_battery_charge_topic", "/fmu/in/sim_battery_charge");
    this->declare_parameter<double>("px4_battery_status_timeout_s", 1.0);
    this->declare_parameter<double>("fallback_battery_voltage_v", 24.0);
    this->declare_parameter<bool>("require_px4_battery_for_charging", true);
    this->declare_parameter<double>("nominal_charging_power_w", 150.0);
    this->declare_parameter<double>("max_charging_power_w", 250.0);
    this->declare_parameter<double>("charging_power_noise_std_w", 5.0);
    this->declare_parameter<double>("charging_ramp_time_s", 1.0);
    this->declare_parameter<double>("trickle_power_w", 0.0);
    this->declare_parameter<double>("fully_charged_voltage_v", 25.2);
    this->declare_parameter<double>("fully_charged_remaining_pct", 0.98);
    this->declare_parameter<std::string>("gz_command_topic", "/sim/charger_gripper/command");
    this->declare_parameter<std::string>("gz_state_topic", "/sim/charger_gripper/state");
    this->declare_parameter<double>("gz_state_timeout_s", 1.0);
    // Qualification only: a false cable latch (false_latch_fault.hpp).
    this->declare_parameter<std::string>("fault_false_latch", "");

    serial_link_ = this->get_parameter("serial_link").as_string();
    status_publish_rate_hz_ = this->get_parameter("status_publish_rate_hz").as_double();
    sim_update_rate_hz_ = this->get_parameter("sim_update_rate_hz").as_double();
    px4_battery_status_timeout_s_ = this->get_parameter("px4_battery_status_timeout_s").as_double();
    fallback_battery_voltage_v_ = this->get_parameter("fallback_battery_voltage_v").as_double();
    require_px4_battery_for_charging_ = this->get_parameter("require_px4_battery_for_charging").as_bool();
    nominal_charging_power_w_ = this->get_parameter("nominal_charging_power_w").as_double();
    max_charging_power_w_ = this->get_parameter("max_charging_power_w").as_double();
    charging_power_noise_std_w_ = this->get_parameter("charging_power_noise_std_w").as_double();
    charging_ramp_time_s_ = this->get_parameter("charging_ramp_time_s").as_double();
    trickle_power_w_ = this->get_parameter("trickle_power_w").as_double();
    fully_charged_voltage_v_ = this->get_parameter("fully_charged_voltage_v").as_double();
    fully_charged_remaining_pct_ = this->get_parameter("fully_charged_remaining_pct").as_double();
    gz_command_topic_ = this->get_parameter("gz_command_topic").as_string();
    gz_state_topic_ = this->get_parameter("gz_state_topic").as_string();
    gz_state_timeout_s_ = this->get_parameter("gz_state_timeout_s").as_double();

    OpenLink();

    auto px4_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    px4_charge_pub_ = this->create_publisher<px4_msgs::msg::SimBatteryCharge>(
      this->get_parameter("px4_battery_charge_topic").as_string(), px4_qos);
    px4_battery_sub_ = this->create_subscription<px4_msgs::msg::BatteryStatus>(
      this->get_parameter("px4_battery_status_topic").as_string(), px4_qos,
      [this](const px4_msgs::msg::BatteryStatus::SharedPtr msg) {
        last_battery_msg_ = *msg;
        last_battery_time_ = this->now();
        have_battery_ = true;
      });
    auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    // The raw Gazebo latch state (diagnosis, and the HIL cycle driver).
    sim_state_pub_ = this->create_publisher<std_msgs::msg::String>("/payload/charger_gripper/sim_state", status_qos);
    battery_source_fresh_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      "/payload/charger_gripper/px4_battery_source_fresh", status_qos);
    // About 1 Hz whatever Gazebo does: the board process is alive.
    state_pub_ = this->create_publisher<std_msgs::msg::String>("~/state", status_qos);

    last_update_time_ = this->now();
    const auto status_period = std::chrono::duration<double>(1.0 / std::max(0.1, status_publish_rate_hz_));
    const auto sim_period = std::chrono::duration<double>(1.0 / std::max(1.0, sim_update_rate_hz_));
    sim_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(sim_period), [this]() {SimulationTick();});
    status_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(status_period), [this]() {SendStatus();});
    link_timer_ = this->create_wall_timer(std::chrono::milliseconds(10), [this]() {ReadLink();});
    state_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {PublishState();});
    StartGzBridge();
    RCLCPP_INFO(
      this->get_logger(), "Simulated charger/gripper board (protocol 2.1) on %s; status at %.2f Hz.",
      serial_link_.c_str(), status_publish_rate_hz_);
  }

  ~SimChargerGripperBoard() override
  {
    if (master_fd_ >= 0) {
      close(master_fd_);
    }
    if (slave_fd_ >= 0) {
      close(slave_fd_);
    }
    std::error_code error;
    if (std::filesystem::is_symlink(serial_link_, error)) {
      std::filesystem::remove(serial_link_, error);
    }
  }

private:
  enum class State {Open, ArmedToClose, Latched, Charging, FullyCharged};

  // ---------------------------------------------------------------- link
  void OpenLink()
  {
    char slave_name[256] = {0};
    if (openpty(&master_fd_, &slave_fd_, slave_name, nullptr, nullptr) != 0) {
      throw std::runtime_error(std::string("openpty failed: ") + std::strerror(errno));
    }
    // Raw both ways and no echo until the driver opens the port; the board
    // side keeps the slave open so the master never reads EIO.
    termios attributes{};
    tcgetattr(slave_fd_, &attributes);
    cfmakeraw(&attributes);
    cfsetispeed(&attributes, B115200);
    cfsetospeed(&attributes, B115200);
    tcsetattr(slave_fd_, TCSANOW, &attributes);
    fcntl(master_fd_, F_SETFL, fcntl(master_fd_, F_GETFL) | O_NONBLOCK);
    const std::filesystem::path link(serial_link_);
    std::error_code error;
    std::filesystem::create_directories(link.parent_path(), error);
    std::filesystem::remove(link, error);
    std::filesystem::create_symlink(slave_name, link, error);
    if (error) {
      throw std::runtime_error("cannot create the serial link " + serial_link_ + ": " + error.message());
    }
  }

  void Write(const uint8_t * data, std::size_t length)
  {
    std::size_t written = 0;
    while (written < length) {
      const ssize_t result = write(master_fd_, data + written, length - written);
      if (result < 0) {
        if (errno == EAGAIN || errno == EINTR) {
          continue;
        }
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000, "Writing to the serial link failed: %s",
          std::strerror(errno));
        return;
      }
      written += static_cast<std::size_t>(result);
    }
  }

  void ReadLink()
  {
    uint8_t buffer[256];
    const double now = MonotonicSeconds();
    for (;;) {
      const ssize_t count = read(master_fd_, buffer, sizeof(buffer));
      if (count <= 0) {
        break;
      }
      for (ssize_t i = 0; i < count; ++i) {
        Handle(parser_.Feed(buffer[i], now));
      }
    }
    Handle(parser_.Poll(now));
  }

  void Handle(const p::CommandParser::Output & out)
  {
    if (out.ack) {
      Write(out.ack->data(), out.ack->size());
    }
    if (!out.command) {
      return;
    }
    if (*out.command == p::Command::kClose) {
      OnClose();
    } else {
      OnOpen();
    }
  }

  // ------------------------------------------------------------ commands
  void OnOpen()
  {
    bool send = false;
    {
      std::lock_guard<std::mutex> lock(gz_state_mutex_);
      false_latch_fault_.OnOpenWritten();
      // Repeated OPENs (the driver resends its commanded state) are no-ops.
      send = state_ != State::Open || latched_ || armed_;
      state_ = State::Open;
      latched_ = false;
      charging_power_w_ = 0.0;
      // The Gazebo latch may still report the latch for a moment.
      open_settle_until_ = MonotonicSeconds() + kOpenSettleS;
    }
    if (send) {
      RCLCPP_INFO(this->get_logger(), "Gripper OPEN: clearing the latch and disarming the Gazebo latch.");
      SendGzCommand("open");
    }
  }

  void OnClose()
  {
    {
      std::lock_guard<std::mutex> lock(gz_state_mutex_);
      if (false_latch_fault_.SuppressRearm()) {
        // The false latch keeps the Gazebo latch disarmed until it ends.
        return;
      }
      if (state_ != State::Open) {
        // Already armed or latched: the driver resends its commanded state.
        return;
      }
      // A new arm cycle (the fault may fire again).
      false_latch_fault_.OnCloseRequested();
      state_ = State::ArmedToClose;
    }
    RCLCPP_INFO(this->get_logger(), "Gripper CLOSE: arming the Gazebo latch.");
    SendGzCommand("armed");
  }

  // ---------------------------------------------------------- simulation
  void SimulationTick()
  {
    UpdateStateAndPower();
    bool latch_confirmed;
    double charging_power_w;
    {
      std::lock_guard<std::mutex> lock(gz_state_mutex_);
      latch_confirmed = LatchConfirmedLocked();
      charging_power_w = charging_power_w_;
    }
    px4_msgs::msg::SimBatteryCharge charge;
    charge.timestamp = this->now().nanoseconds() / 1000;
    charge.charging_enabled = latch_confirmed && charging_power_w > 0.1;
    charge.charging_power_w = charge.charging_enabled ? static_cast<float>(charging_power_w) : 0.0f;
    px4_charge_pub_->publish(charge);
  }

  void UpdateStateAndPower()
  {
    std::lock_guard<std::mutex> lock(gz_state_mutex_);
    const auto now = this->now();
    const auto dt = std::max(0.001, (now - last_update_time_).seconds());
    last_update_time_ = now;
    const bool latch_confirmed = LatchConfirmedLocked();
    if (!latch_confirmed && (state_ == State::Latched || state_ == State::Charging ||
      state_ == State::FullyCharged))
    {
      state_ = State::ArmedToClose;
    }
    // Armed and latched; or the board (re)started on a latched Gazebo
    // gripper (not just after an OPEN, while the latch still reports).
    if (latch_confirmed && (state_ == State::ArmedToClose ||
      (state_ == State::Open && MonotonicSeconds() > open_settle_until_)))
    {
      state_ = State::Latched;
    }
    if (latch_confirmed && state_ == State::Latched) {
      state_ = BatteryFull() ? State::FullyCharged : State::Charging;
    }
    if (state_ == State::Charging && BatteryFull()) {
      state_ = State::FullyCharged;
    }
    if (state_ == State::FullyCharged && !BatteryFull()) {
      state_ = State::Charging;
    }
    if (!latch_confirmed) {
      charging_power_w_ = 0.0;
      return;
    }
    double target_power_w = 0.0;
    if (state_ == State::Charging) {
      if (!require_px4_battery_for_charging_ || BatteryFresh()) {
        target_power_w = nominal_charging_power_w_;
      }
    } else if (state_ == State::FullyCharged) {
      target_power_w = trickle_power_w_;
    }
    const double ramp_time = std::max(1e-3, charging_ramp_time_s_);
    const double max_delta = max_charging_power_w_ * dt / ramp_time;
    charging_power_w_ += Clamp(target_power_w - charging_power_w_, -max_delta, max_delta);
    if (charging_power_w_ > 0.0 && charging_power_noise_std_w_ > 0.0) {
      charging_power_w_ += noise_(random_) * charging_power_noise_std_w_;
    }
    charging_power_w_ = Clamp(charging_power_w_, 0.0, max_charging_power_w_);
  }

  // The status frame, at the board's rate, while the Gazebo state is fresh.
  void SendStatus()
  {
    const bool gazebo_latched = LatchConfirmed();
    bool drop_gazebo_latch = false;
    bool fault_active = false;
    bool fault_charging = false;
    bool reported_closed = gazebo_latched;
    State state;
    double charging_power_w;
    {
      std::lock_guard<std::mutex> lock(gz_state_mutex_);
      false_latch_fault_.Configure(this->get_parameter("fault_false_latch").as_string());
      drop_gazebo_latch = false_latch_fault_.OnFrame(gazebo_latched);
      fault_active = false_latch_fault_.active();
      fault_charging = false_latch_fault_.ReportCharging();
      reported_closed = false_latch_fault_.ReportedClosed(gazebo_latched);
      if (drop_gazebo_latch) {
        // Nothing holds the vehicle: the gripper is disarmed until the next CLOSE after the fault.
        latched_ = false;
        charging_power_w_ = 0.0;
        state_ = State::Open;
        open_settle_until_ = MonotonicSeconds() + kOpenSettleS;
      }
      if (false_latch_fault_.PatternDone()) {
        false_latch_fault_.End();
        RCLCPP_WARN(this->get_logger(), "FAULT fault_false_latch: pattern reported; the next CLOSE re-arms.");
      }
      state = state_;
      charging_power_w = charging_power_w_;
    }
    if (drop_gazebo_latch) {
      RCLCPP_WARN(
        this->get_logger(),
        "FAULT fault_false_latch=%s: dropping the Gazebo latch (nothing holds the vehicle) and reporting a "
        "false latch.", this->get_parameter("fault_false_latch").as_string().c_str());
      SendGzCommand("open");
    }
    if (fault_active) {
      charging_power_w = fault_charging ? nominal_charging_power_w_ : 0.0;
      state = fault_charging ? State::Charging : State::ArmedToClose;
    }
    std_msgs::msg::Bool battery_source_fresh;
    battery_source_fresh.data = BatteryFresh() && last_battery_msg_.voltage_v > 0.0f;
    battery_source_fresh_pub_->publish(battery_source_fresh);
    if (!GzStateFresh()) {
      return;  // no Gazebo latch state: the board says nothing
    }
    p::StatusData data;
    data.counter = counter_++;
    data.battery_voltage_x100 = static_cast<uint16_t>(Clamp(std::round(BatteryVoltage() * 100.0), 0.0, 65535.0));
    data.charging_power_x10 = static_cast<uint16_t>(Clamp(std::round(charging_power_w * 10.0), 0.0, 65535.0));
    if (state == State::FullyCharged) {
      data.charger_status = kChargerFullyCharged;
    } else if (state == State::Charging && charging_power_w > 0.1) {
      data.charger_status = kChargerCharging;
    } else {
      data.charger_status = kChargerDisabled;
    }
    data.operating_mode = reported_closed ? kMode1 : kModeOpen;
    data.gripper_status = reported_closed ? kGripperClosed : kGripperOpen;
    po_phase_high_ = !po_phase_high_;
    // The sensed core current: line current through a closed core drives the
    // mean away from mid-scale, beyond the threshold of the phase.
    const int16_t threshold = parameters_.Get(po_phase_high_ ? p::kThresholdHigh : p::kThresholdLow);
    if (reported_closed) {
      data.sensed_current_raw = static_cast<uint16_t>(po_phase_high_ ? threshold + 150 : std::max(0, threshold - 150));
    } else {
      data.sensed_current_raw = kAdcMidScale;
    }
    data.flags = static_cast<uint8_t>((po_phase_high_ ? p::kFlagPoHigh : 0) |
      (parameters_.defaults_in_effect() ? p::kFlagDefaultsInEffect : 0));
    const auto frame = p::EncodeStatus(data);
    Write(frame.data(), frame.size());
    ++frames_sent_;
    if (frames_sent_ <= 3) {
      RCLCPP_INFO(
        this->get_logger(), "Sent status frame %lu: gripper %s, charger %u, %.1f W.",
        static_cast<unsigned long>(frames_sent_), reported_closed ? "CLOSED" : "OPEN",
        static_cast<unsigned>(data.charger_status), charging_power_w);
    }
  }

  void PublishState()
  {
    std_msgs::msg::String msg;
    bool latched;
    {
      std::lock_guard<std::mutex> lock(gz_state_mutex_);
      latched = latched_;
    }
    msg.data = "link=" + serial_link_ + ";gazebo_fresh=" + (GzStateFresh() ? "1" : "0") +
      ";latched=" + (latched ? "1" : "0") + ";frames=" + std::to_string(frames_sent_) +
      ";defaults=" + (parameters_.defaults_in_effect() ? "1" : "0") +
      ";threshold_high=" + std::to_string(parameters_.Get(p::kThresholdHigh)) +
      ";threshold_low=" + std::to_string(parameters_.Get(p::kThresholdLow)) +
      ";charger_power_threshold=" + std::to_string(parameters_.Get(p::kChargerPowerThreshold));
    state_pub_->publish(msg);
  }

  // -------------------------------------------------------------- Gazebo
  void OnGzState(const gz::msgs::StringMsg & msg)
  {
    const auto now_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    // Gazebo's state is the simulated world's: its freshness is judged on the
    // node's clock (simulation time under use_sim_time), so a simulation
    // slower than real time does not make it stale.
    last_gz_state_ros_ns_.store(this->get_clock()->now().nanoseconds());
    gz_state_received_.store(true);
    const auto & data = msg.data();
    std_msgs::msg::String sim_state;
    sim_state.data = data;
    sim_state_pub_->publish(sim_state);
    const bool triggered = data.find("triggered=1") != std::string::npos;
    const bool latched = data.find("latched=1") != std::string::npos;
    const bool armed = data.find("armed=1") != std::string::npos;
    bool should_log = false;
    {
      std::lock_guard<std::mutex> lock(gz_state_mutex_);
      latched_ = latched;
      armed_ = armed;
      if (latched_ && state_ == State::ArmedToClose) {
        state_ = State::Latched;
      }
      const bool changed = armed != last_logged_armed_ || triggered != last_logged_triggered_ ||
        latched != last_logged_latched_;
      constexpr int64_t log_interval_ns = 1000000000LL;
      should_log = changed || (armed && !latched && now_steady_ns - last_gz_log_steady_ns_ >= log_interval_ns);
      if (should_log) {
        last_gz_log_steady_ns_ = now_steady_ns;
        last_logged_armed_ = armed;
        last_logged_triggered_ = triggered;
        last_logged_latched_ = latched;
      }
    }
    if (should_log) {
      RCLCPP_INFO(
        this->get_logger(), "Sim gripper state: armed=%s triggered=%s latched=%s conductor=%s raw=[%s]",
        armed ? "true" : "false", triggered ? "true" : "false", latched ? "true" : "false",
        ExtractField(data, "conductor").c_str(), data.c_str());
    }
  }

  static std::string ExtractField(const std::string & data, const std::string & key)
  {
    const std::string token = key + "=";
    const auto begin = data.find(token);
    if (begin == std::string::npos) {
      return {};
    }
    const auto value_begin = begin + token.size();
    const auto end = data.find(';', value_begin);
    return data.substr(value_begin, end == std::string::npos ? std::string::npos : end - value_begin);
  }

  void StartGzBridge()
  {
    if (gz_bridge_ready_.load() || gz_bridge_initializing_.exchange(true)) {
      return;
    }
    std::thread(
      [this]() {
        auto publisher = gz_node_.Advertise<gz::msgs::StringMsg>(gz_command_topic_);
        if (!publisher || !gz_node_.Subscribe(gz_state_topic_, &SimChargerGripperBoard::OnGzState, this)) {
          RCLCPP_ERROR(
            this->get_logger(), "Cannot connect the Gazebo latch topics [%s] and [%s]",
            gz_command_topic_.c_str(), gz_state_topic_.c_str());
          gz_bridge_initializing_.store(false);
          return;
        }
        {
          std::lock_guard<std::mutex> lock(gz_command_mutex_);
          gz_command_pub_ = publisher;
        }
        gz_bridge_ready_.store(true);
        gz_bridge_initializing_.store(false);
        RCLCPP_INFO(this->get_logger(), "Simulated charger/gripper Gazebo bridge ready.");
      }).detach();
  }

  bool SendGzCommand(const std::string & command)
  {
    gz::transport::Node::Publisher publisher;
    {
      std::lock_guard<std::mutex> lock(gz_command_mutex_);
      if (!gz_bridge_ready_.load() || !gz_command_pub_) {
        RCLCPP_ERROR(
          this->get_logger(), "Cannot send the Gazebo latch command [%s]: the Gazebo bridge is not ready",
          command.c_str());
        StartGzBridge();
        return false;
      }
      publisher = gz_command_pub_;
    }
    const auto logger = this->get_logger();
    std::thread(
      [publisher, command, logger]() mutable {
        gz::msgs::StringMsg msg;
        msg.set_data(command);
        if (!publisher.Publish(msg)) {
          RCLCPP_ERROR(logger, "Publishing the Gazebo latch command [%s] failed", command.c_str());
        }
      }).detach();
    return true;
  }

  bool GzStateFresh() const
  {
    if (!gz_state_received_.load()) {
      return false;
    }
    const auto last = last_gz_state_ros_ns_.load();
    const auto now_ns = this->get_clock()->now().nanoseconds();
    return static_cast<double>(now_ns - last) / 1e9 <= gz_state_timeout_s_;
  }

  bool LatchConfirmed() const
  {
    std::lock_guard<std::mutex> lock(gz_state_mutex_);
    return LatchConfirmedLocked();
  }

  bool LatchConfirmedLocked() const {return latched_ && GzStateFresh();}

  // ------------------------------------------------------------- battery
  bool BatteryFresh() const
  {
    return have_battery_ && (this->now() - last_battery_time_).seconds() <= px4_battery_status_timeout_s_;
  }

  double BatteryVoltage() const
  {
    if (BatteryFresh() && last_battery_msg_.voltage_v > 0.0f) {
      return last_battery_msg_.voltage_v;
    }
    return fallback_battery_voltage_v_;
  }

  bool BatteryFull() const
  {
    if (BatteryFresh() && (last_battery_msg_.remaining >= fully_charged_remaining_pct_ ||
      last_battery_msg_.voltage_v >= fully_charged_voltage_v_))
    {
      return true;
    }
    return BatteryVoltage() >= fully_charged_voltage_v_;
  }

  std::string serial_link_;
  int master_fd_{-1};
  int slave_fd_{-1};
  p::Parameters parameters_;
  p::CommandParser parser_{parameters_};
  uint8_t counter_{0};
  bool po_phase_high_{false};
  uint64_t frames_sent_{0};

  State state_{State::Open};
  double open_settle_until_{0.0};
  bool latched_{false};
  bool armed_{false};
  bool last_logged_armed_{false};
  bool last_logged_triggered_{false};
  bool last_logged_latched_{false};
  int64_t last_gz_log_steady_ns_{0};
  FalseLatchFault false_latch_fault_;
  mutable std::mutex gz_state_mutex_;
  double status_publish_rate_hz_{1.0};
  double sim_update_rate_hz_{50.0};
  double px4_battery_status_timeout_s_{1.0};
  double fallback_battery_voltage_v_{24.0};
  bool require_px4_battery_for_charging_{true};
  double nominal_charging_power_w_{150.0};
  double max_charging_power_w_{250.0};
  double charging_power_noise_std_w_{5.0};
  double charging_ramp_time_s_{1.0};
  double trickle_power_w_{0.0};
  double fully_charged_voltage_v_{25.2};
  double fully_charged_remaining_pct_{0.98};
  double charging_power_w_{0.0};
  bool have_battery_{false};
  px4_msgs::msg::BatteryStatus last_battery_msg_{};
  rclcpp::Time last_battery_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  std::string gz_command_topic_;
  std::string gz_state_topic_;
  double gz_state_timeout_s_{1.0};
  std::atomic<int64_t> last_gz_state_ros_ns_{0};
  std::atomic<bool> gz_state_received_{false};
  gz::transport::Node gz_node_;
  gz::transport::Node::Publisher gz_command_pub_;
  std::mutex gz_command_mutex_;
  std::atomic_bool gz_bridge_initializing_{false};
  std::atomic_bool gz_bridge_ready_{false};
  std::mt19937 random_{std::random_device{}()};
  std::normal_distribution<double> noise_{0.0, 1.0};

  rclcpp::Publisher<px4_msgs::msg::SimBatteryCharge>::SharedPtr px4_charge_pub_;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr px4_battery_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sim_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr battery_source_fresh_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr sim_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr link_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace magnetic_charger_gripper_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<magnetic_charger_gripper_sim::SimChargerGripperBoard>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
