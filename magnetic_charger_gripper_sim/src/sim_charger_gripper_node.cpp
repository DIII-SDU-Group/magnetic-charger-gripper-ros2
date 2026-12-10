// The simulated magnetic charger/gripper board (README.md, "Simulated board").
//
// A lifecycle node with the driver's topics and services, the same OPEN gate
// and operator override (gripper_safety.hpp), and the bench override with the
// integrator's interlock plugin (bench_interlock.hpp). The gripper itself is
// a Gazebo model that latches onto a conductor; the node talks to it over
// gz-transport string messages (README.md, "Gazebo latch protocol").

#include <magnetic_charger_gripper_sim/false_latch_fault.hpp>
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <magnetic_charger_gripper_interfaces/msg/charger_operating_mode.hpp>
#include <magnetic_charger_gripper_interfaces/msg/charger_status.hpp>
#include <magnetic_charger_gripper_interfaces/msg/gripper_command_state.hpp>
#include <magnetic_charger_gripper_interfaces/msg/gripper_status.hpp>
#include <magnetic_charger_gripper_interfaces/srv/gripper_bench_open.hpp>
#include <magnetic_charger_gripper_interfaces/srv/gripper_command.hpp>
#include <pluginlib/class_loader.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/sim_battery_charge.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position_setpoint.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <magnetic_charger_gripper_sim/bench_interlock.hpp>
#include <magnetic_charger_gripper_sim/gripper_safety.hpp>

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

namespace safety = magnetic_charger_gripper_sim::gripper_safety;

}  // namespace

class SimChargerGripperNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  SimChargerGripperNode()
  : rclcpp_lifecycle::LifecycleNode("charger_gripper", "/payload/charger_gripper")
  {
    // The real charger/gripper board publishes its status (gripper,
    // charger, battery voltage, charging power, operating mode) at 1 Hz; the
    // stack sees the gripper close up to about 1 s after contact.
    this->declare_parameter<double>("status_publish_rate_hz", 1.0);
    // The simulation itself (gripper state, charging power and PX4's
    // simulated battery charge input, which PX4 drops after
    // SIM_BAT_CHG_TOUT = 1 s) runs faster than the board's status.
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
    // The integrator's bench interlock plugin ("" for none; bench_interlock.hpp).
    this->declare_parameter<std::string>("bench_interlock", "");

    this->status_publish_rate_hz_ = this->get_parameter("status_publish_rate_hz").as_double();
    this->sim_update_rate_hz_ = this->get_parameter("sim_update_rate_hz").as_double();
    this->px4_battery_status_timeout_s_ =
      this->get_parameter("px4_battery_status_timeout_s").as_double();
    this->fallback_battery_voltage_v_ =
      this->get_parameter("fallback_battery_voltage_v").as_double();
    this->require_px4_battery_for_charging_ =
      this->get_parameter("require_px4_battery_for_charging").as_bool();
    this->nominal_charging_power_w_ =
      this->get_parameter("nominal_charging_power_w").as_double();
    this->max_charging_power_w_ =
      this->get_parameter("max_charging_power_w").as_double();
    this->charging_power_noise_std_w_ =
      this->get_parameter("charging_power_noise_std_w").as_double();
    this->charging_ramp_time_s_ =
      this->get_parameter("charging_ramp_time_s").as_double();
    this->trickle_power_w_ = this->get_parameter("trickle_power_w").as_double();
    this->fully_charged_voltage_v_ =
      this->get_parameter("fully_charged_voltage_v").as_double();
    this->fully_charged_remaining_pct_ =
      this->get_parameter("fully_charged_remaining_pct").as_double();
    this->px4_battery_status_topic_ =
      this->get_parameter("px4_battery_status_topic").as_string();
    this->px4_battery_charge_topic_ =
      this->get_parameter("px4_battery_charge_topic").as_string();
    this->gz_command_topic_ = this->get_parameter("gz_command_topic").as_string();
    this->gz_state_topic_ = this->get_parameter("gz_state_topic").as_string();
    this->gz_state_timeout_s_ = this->get_parameter("gz_state_timeout_s").as_double();
    this->last_update_time_ = this->now();
  }

private:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  enum class State
  {
    Open,
    ArmedToClose,
    Latched,
    Charging,
    FullyCharged,
  };

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    // A missing or broken interlock fails the configure transition.
    const auto interlock = this->get_parameter("bench_interlock").as_string();
    if (!interlock.empty()) {
      try {
        this->bench_interlock_loader_ = std::make_unique<pluginlib::ClassLoader<BenchInterlock>>(
          "magnetic_charger_gripper_sim", "magnetic_charger_gripper_sim::BenchInterlock");
        this->bench_interlock_ = this->bench_interlock_loader_->createSharedInstance(interlock);
        this->bench_interlock_->Initialize(*this);
      } catch (const std::exception & error) {
        RCLCPP_FATAL(
          this->get_logger(), "Cannot load the bench interlock '%s': %s", interlock.c_str(), error.what());
        this->DestroyBenchInterlock();
        return CallbackReturn::FAILURE;
      }
      RCLCPP_INFO(this->get_logger(), "Bench interlock: %s.", interlock.c_str());
    }

    auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    auto px4_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    this->gripper_status_pub_ =
      this->create_publisher<magnetic_charger_gripper_interfaces::msg::GripperStatus>("gripper_status", status_qos);
    this->battery_voltage_pub_ =
      this->create_publisher<std_msgs::msg::Float32>("battery_voltage", status_qos);
    this->battery_source_fresh_pub_ =
      this->create_publisher<std_msgs::msg::Bool>("px4_battery_source_fresh", status_qos);
    this->charging_power_pub_ =
      this->create_publisher<std_msgs::msg::Float32>("charging_power", status_qos);
    this->charger_status_pub_ =
      this->create_publisher<magnetic_charger_gripper_interfaces::msg::ChargerStatus>("charger_status", status_qos);
    this->charger_operating_mode_pub_ =
      this->create_publisher<magnetic_charger_gripper_interfaces::msg::ChargerOperatingMode>(
        "charger_operating_mode", status_qos);
    this->px4_charge_pub_ =
      this->create_publisher<px4_msgs::msg::SimBatteryCharge>(
        this->px4_battery_charge_topic_, px4_qos);
    this->sim_state_pub_ = this->create_publisher<std_msgs::msg::String>("sim_state", status_qos);

    this->px4_battery_sub_ =
      this->create_subscription<px4_msgs::msg::BatteryStatus>(
        this->px4_battery_status_topic_, px4_qos,
        [this](const px4_msgs::msg::BatteryStatus::SharedPtr msg) {
          this->last_battery_msg_ = *msg;
          this->last_battery_time_ = this->now();
          this->have_battery_ = true;
        });

    this->gripper_commanded_pub_ =
      this->create_publisher<magnetic_charger_gripper_interfaces::msg::GripperCommandState>(
        "gripper_commanded", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

    // The OPEN gate's inputs (PX4's uXRCE-DDS topics are best effort).
    auto px4_sensor_qos = rclcpp::SensorDataQoS();
    this->vehicle_status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status_v1", px4_sensor_qos,
      [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
        this->px4_.OnVehicleStatus(msg->arming_state, MonotonicSeconds());
      });
    this->land_detected_sub_ = this->create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "/fmu/out/vehicle_land_detected", px4_sensor_qos,
      [this](const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
        this->px4_.OnLandDetected(
          msg->landed, msg->maybe_landed, msg->ground_contact, msg->freefall, MonotonicSeconds());
      });
    this->position_setpoint_sub_ =
      this->create_subscription<px4_msgs::msg::VehicleLocalPositionSetpoint>(
      "/fmu/out/vehicle_local_position_setpoint", px4_sensor_qos,
      [this](const px4_msgs::msg::VehicleLocalPositionSetpoint::SharedPtr msg) {
        this->px4_.OnPositionSetpoint(msg->thrust[2], msg->acceleration[2], MonotonicSeconds());
      });

    // A fresh commanded state: unknown until the first board status (with
    // a fresh Gazebo latch state) after activation sets it.
    this->controller_ = std::make_unique<safety::GripperController>(
      [this](const std::string & command) {return this->WriteGripperCommand(command);},
      &this->px4_,
      [this](int level, const std::string & message) {
        if (level >= 2) {
          RCLCPP_ERROR(this->get_logger(), "Charger/gripper: %s", message.c_str());
        } else if (level == 1) {
          RCLCPP_WARN(this->get_logger(), "Charger/gripper: %s", message.c_str());
        } else {
          RCLCPP_INFO(this->get_logger(), "Charger/gripper: %s", message.c_str());
        }
      },
      false);

    this->gripper_command_srv_ =
      this->create_service<magnetic_charger_gripper_interfaces::srv::GripperCommand>(
        "gripper_command",
        [this](
          const std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperCommand::Request> request,
          std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperCommand::Response> response) {
          this->HandleGripperCommand(request, response);
        });
    this->bench_open_srv_ =
      this->create_service<magnetic_charger_gripper_interfaces::srv::GripperBenchOpen>(
        "bench_open",
        [this](
          const std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperBenchOpen::Request> request,
          std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperBenchOpen::Response> response) {
          this->HandleBenchOpen(request, response);
        });

    this->state_ = State::Open;
    this->latched_ = false;
    this->triggered_ = false;
    this->last_logged_armed_ = false;
    this->last_logged_triggered_ = false;
    this->last_logged_latched_ = false;
    this->last_gz_log_steady_ns_ = 0;
    this->charging_power_w_ = 0.0;
    this->last_gz_state_steady_ns_.store(0);
    this->last_update_time_ = this->now();
    this->status_publish_count_ = 0;
    RCLCPP_INFO(this->get_logger(), "Simulated charger gripper configured.");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(this->get_logger(), "Activating simulated charger gripper.");
    this->gripper_status_pub_->on_activate();
    this->battery_voltage_pub_->on_activate();
    this->battery_source_fresh_pub_->on_activate();
    this->charging_power_pub_->on_activate();
    this->charger_status_pub_->on_activate();
    this->charger_operating_mode_pub_->on_activate();
    this->px4_charge_pub_->on_activate();
    this->gripper_commanded_pub_->on_activate();
    // Nothing is commanded until the board's first status after activation.
    this->controller_->LinkOpened(MonotonicSeconds());

    const auto status_period = std::chrono::duration<double>(
      1.0 / std::max(0.1, this->status_publish_rate_hz_));
    const auto sim_period = std::chrono::duration<double>(
      1.0 / std::max(1.0, this->sim_update_rate_hz_));
    this->last_update_time_ = this->now();
    this->sim_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(sim_period),
      [this]() { this->SimulationTick(); });
    this->status_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(status_period),
      [this]() { this->PublishStatus(); });
    // The real node's command period: withdraws an unconfirmed OPEN.
    this->command_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500), [this]() {
        this->controller_->Tick(MonotonicSeconds());
        this->PublishCommandedStateIfDirty();
      });
    this->commanded_state_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), [this]() { this->PublishCommandedState(); });
    this->StartGzBridge();
    RCLCPP_INFO(
      this->get_logger(),
      "Simulated charger gripper active: board status at %.2f Hz, simulation at %.2f Hz.",
      this->status_publish_rate_hz_, this->sim_update_rate_hz_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    // Stop commanding; command no state change (the gripper stays as it is,
    // like the real board).
    this->status_timer_.reset();
    this->sim_timer_.reset();
    this->command_timer_.reset();
    this->commanded_state_timer_.reset();
    this->controller_->LinkClosed(MonotonicSeconds());

    this->gripper_status_pub_->on_deactivate();
    this->battery_voltage_pub_->on_deactivate();
    this->battery_source_fresh_pub_->on_deactivate();
    this->charging_power_pub_->on_deactivate();
    this->charger_status_pub_->on_deactivate();
    this->charger_operating_mode_pub_->on_deactivate();
    this->px4_charge_pub_->on_deactivate();
    this->gripper_commanded_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    this->status_timer_.reset();
    this->sim_timer_.reset();
    this->command_timer_.reset();
    this->commanded_state_timer_.reset();
    this->gripper_command_srv_.reset();
    this->bench_open_srv_.reset();
    this->controller_.reset();
    this->gripper_commanded_pub_.reset();
    this->vehicle_status_sub_.reset();
    this->land_detected_sub_.reset();
    this->position_setpoint_sub_.reset();
    this->DestroyBenchInterlock();
    this->px4_battery_sub_.reset();
    this->gripper_status_pub_.reset();
    this->battery_voltage_pub_.reset();
    this->battery_source_fresh_pub_.reset();
    this->charging_power_pub_.reset();
    this->charger_status_pub_.reset();
    this->charger_operating_mode_pub_.reset();
    this->px4_charge_pub_.reset();
    {
      std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
      this->state_ = State::Open;
      this->latched_ = false;
      this->triggered_ = false;
      this->charging_power_w_ = 0.0;
    }
    this->last_gz_state_steady_ns_.store(0);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    // Nothing is commanded on shutdown.
    this->DestroyBenchInterlock();
    this->status_timer_.reset();
    this->sim_timer_.reset();
    this->command_timer_.reset();
    this->commanded_state_timer_.reset();
    this->charging_power_w_ = 0.0;
    return CallbackReturn::SUCCESS;
  }

  void HandleGripperCommand(
    const std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperCommand::Request> request,
    std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperCommand::Response> response)
  {
    using Request = magnetic_charger_gripper_interfaces::srv::GripperCommand::Request;
    if (request->gripper_command != Request::GRIPPER_COMMAND_OPEN &&
      request->gripper_command != Request::GRIPPER_COMMAND_CLOSE)
    {
      response->gripper_command_response =
        magnetic_charger_gripper_interfaces::srv::GripperCommand::Response::GRIPPER_COMMAND_RESPONSE_INVALID_COMMAND;
      response->message = "invalid gripper command";
      return;
    }
    const bool open = request->gripper_command == Request::GRIPPER_COMMAND_OPEN;
    // Set only by an operator's explicit Open and Close.
    const bool operator_override = request->operator_override;
    RCLCPP_INFO(
      this->get_logger(), "Gripper command %s received%s.", open ? "OPEN" : "CLOSE",
      operator_override ? " (operator override, GUI)" : "");
    if (!open) {
      std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
      this->false_latch_fault_.OnCloseRequested();
    }
    const auto result = this->controller_->Request(
      open ? safety::kCommandOpen : safety::kCommandClose, MonotonicSeconds(), operator_override);
    response->gripper_command_response = result.code;
    response->message = result.message;
    this->PublishCommandedState();
  }

  void HandleBenchOpen(
    const std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperBenchOpen::Request> request,
    std::shared_ptr<magnetic_charger_gripper_interfaces::srv::GripperBenchOpen::Response> response)
  {
    const std::string requested_by = request->requested_by.empty() ? "unknown" : request->requested_by;
    RCLCPP_WARN(this->get_logger(), "Bench OPEN requested by %s.", requested_by.c_str());
    if (request->confirmation != magnetic_charger_gripper_interfaces::srv::GripperBenchOpen::Request::CONFIRMATION) {
      response->response = magnetic_charger_gripper_interfaces::srv::GripperBenchOpen::Response::RESPONSE_REFUSED;
      response->message = "bench OPEN refused: the confirmation does not match";
      RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
      return;
    }
    const double now = MonotonicSeconds();
    const auto context =
      this->bench_interlock_ ? this->bench_interlock_->Problem(now) : std::optional<std::string>{};
    const auto result = this->controller_->BenchOpen(context, now);
    if (result.code == safety::kResponseSuccess) {
      RCLCPP_ERROR(
        this->get_logger(),
        "BENCH OVERRIDE by %s: OPEN commanded on a disarmed, landed aircraft "
        "(bench_open).", requested_by.c_str());
    }
    response->response = result.code;
    response->message = result.message;
    this->PublishCommandedState();
  }

  // The controller's writer: the Gazebo latch command.
  bool WriteGripperCommand(const std::string & command)
  {
    if (command == "open") {
      {
        std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
        this->false_latch_fault_.OnOpenWritten();
        this->state_ = State::Open;
        this->latched_ = false;
        this->triggered_ = false;
        this->charging_power_w_ = 0.0;
      }
      RCLCPP_INFO(this->get_logger(), "Gripper OPEN: clearing latch and disarming Gazebo latch.");
      return this->SendGzCommand("open");
    }
    {
      std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
      if (this->false_latch_fault_.SuppressRearm()) {
        // The false latch keeps the Gazebo latch disarmed until the next
        // CLOSE request (the periodic resend does not re-arm it).
        return true;
      }
      if (this->state_ == State::Open) {
        this->state_ = State::ArmedToClose;
      }
    }
    RCLCPP_INFO(this->get_logger(), "Gripper CLOSE: arming Gazebo latch.");
    return this->SendGzCommand("armed");
  }

  void PublishCommandedState()
  {
    if (!this->controller_ || !this->gripper_commanded_pub_ ||
      !this->gripper_commanded_pub_->is_activated())
    {
      return;
    }
    const double now_mono = MonotonicSeconds();
    const auto now = this->now();
    const auto state = this->controller_->State(now_mono);
    magnetic_charger_gripper_interfaces::msg::GripperCommandState msg;
    msg.stamp = now;
    msg.command = state.command;
    if (state.last_command_time) {
      msg.last_command_time =
        now - rclcpp::Duration::from_seconds(std::max(0.0, now_mono - *state.last_command_time));
    }
    msg.board_status = state.board_status;
    msg.board_frame_age_s = static_cast<float>(state.board_frame_age_s);
    msg.last_refusal_reason = state.last_refusal_reason;
    this->gripper_commanded_pub_->publish(msg);
    this->controller_->TakeDirty();
  }

  void PublishCommandedStateIfDirty()
  {
    if (this->controller_ && this->controller_->TakeDirty()) {
      this->PublishCommandedState();
    }
  }

  void OnGzState(const gz::msgs::StringMsg & msg)
  {
    const auto now_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    this->last_gz_state_steady_ns_.store(now_steady_ns);
    const auto & data = msg.data();
    if (this->sim_state_pub_) {
      std_msgs::msg::String sim_state;
      sim_state.data = data;
      this->sim_state_pub_->publish(sim_state);
    }

    const bool triggered = data.find("triggered=1") != std::string::npos;
    const bool latched = data.find("latched=1") != std::string::npos;
    const bool armed = data.find("armed=1") != std::string::npos;
    std::string conductor_id;
    const auto conductor_pos = data.find("conductor=");
    if (conductor_pos != std::string::npos) {
      const auto end = data.find(';', conductor_pos);
      conductor_id = data.substr(
        conductor_pos + std::string("conductor=").size(),
        end == std::string::npos ? std::string::npos :
        end - conductor_pos - std::string("conductor=").size());
    }

    bool state_changed = false;
    bool should_log = false;
    {
      std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
      this->triggered_ = triggered;
      this->latched_ = latched;
      this->latched_conductor_id_ = conductor_id;
      if (this->latched_ && this->state_ == State::ArmedToClose) {
        this->state_ = State::Latched;
      }
      state_changed =
        armed != this->last_logged_armed_ ||
        triggered != this->last_logged_triggered_ ||
        latched != this->last_logged_latched_;
      constexpr int64_t log_interval_ns = 1000000000LL;
      should_log = state_changed ||
        (armed && !latched && now_steady_ns - this->last_gz_log_steady_ns_ >= log_interval_ns);
      if (should_log) {
        this->last_gz_log_steady_ns_ = now_steady_ns;
        this->last_logged_armed_ = armed;
        this->last_logged_triggered_ = triggered;
        this->last_logged_latched_ = latched;
      }
    }

    if (should_log) {
      RCLCPP_INFO(
        this->get_logger(),
        "Sim gripper state: armed=%s triggered=%s latched=%s conductor=%s nearest=(%s,%s,%s) closest=(%s,%s,%s) closest_distance=%s latch_radius=%s seated_error=%s raw=[%s]",
        armed ? "true" : "false",
        triggered ? "true" : "false",
        latched ? "true" : "false",
        this->ExtractField(data, "conductor").c_str(),
        this->ExtractField(data, "nearest_local_x").c_str(),
        this->ExtractField(data, "nearest_local_y").c_str(),
        this->ExtractField(data, "nearest_local_z").c_str(),
        this->ExtractField(data, "closest_local_x").c_str(),
        this->ExtractField(data, "closest_local_y").c_str(),
        this->ExtractField(data, "closest_local_z").c_str(),
        this->ExtractField(data, "closest_distance").c_str(),
        this->ExtractField(data, "latch_radius").c_str(),
        this->ExtractField(data, "seated_error").c_str(),
        data.c_str());
    }
  }

  std::string ExtractField(const std::string & data, const std::string & key) const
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
    if (this->gz_bridge_ready_.load() || this->gz_bridge_initializing_.exchange(true)) {
      return;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Starting simulated charger gripper Gazebo bridge: command=[%s] state=[%s]",
      this->gz_command_topic_.c_str(), this->gz_state_topic_.c_str());

    std::thread(
      [this]() {
        auto publisher = this->gz_node_.Advertise<gz::msgs::StringMsg>(this->gz_command_topic_);
        if (!publisher) {
          RCLCPP_ERROR(
            this->get_logger(), "Failed to advertise Gazebo charger/gripper command topic [%s]",
            this->gz_command_topic_.c_str());
          this->gz_bridge_initializing_.store(false);
          return;
        }

        if (!this->gz_node_.Subscribe(
            this->gz_state_topic_, &SimChargerGripperNode::OnGzState, this))
        {
          RCLCPP_ERROR(
            this->get_logger(), "Failed to subscribe to Gazebo charger/gripper state topic [%s]",
            this->gz_state_topic_.c_str());
          this->gz_bridge_initializing_.store(false);
          return;
        }

        {
          std::lock_guard<std::mutex> lock(this->gz_command_mutex_);
          this->gz_command_pub_ = publisher;
        }
        this->gz_bridge_ready_.store(true);
        this->gz_bridge_initializing_.store(false);
        RCLCPP_INFO(this->get_logger(), "Simulated charger gripper Gazebo bridge ready.");
      }).detach();
  }

  bool SendGzCommand(const std::string & command)
  {
    gz::transport::Node::Publisher publisher;
    {
      std::lock_guard<std::mutex> lock(this->gz_command_mutex_);
      if (!this->gz_bridge_ready_.load() || !this->gz_command_pub_) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Cannot send Gazebo charger/gripper command [%s]: Gazebo bridge is not ready",
          command.c_str());
        this->StartGzBridge();
        return false;
      }
      publisher = this->gz_command_pub_;
    }

    const auto logger = this->get_logger();
    std::thread(
      [publisher, command, logger]() mutable {
        gz::msgs::StringMsg msg;
        msg.set_data(command);
        if (!publisher.Publish(msg)) {
          RCLCPP_ERROR(logger, "Failed to publish Gazebo charger/gripper command [%s]", command.c_str());
        }
      }).detach();
    return true;
  }

  bool BatteryFresh() const
  {
    if (!this->have_battery_) {
      return false;
    }
    return (this->now() - this->last_battery_time_).seconds() <=
      this->px4_battery_status_timeout_s_;
  }

  double BatteryVoltage() const
  {
    if (this->BatteryFresh() && this->last_battery_msg_.voltage_v > 0.0f) {
      return this->last_battery_msg_.voltage_v;
    }
    return this->fallback_battery_voltage_v_;
  }

  bool BatteryFull() const
  {
    if (this->BatteryFresh()) {
      if (this->last_battery_msg_.remaining >= this->fully_charged_remaining_pct_) {
        return true;
      }
      if (this->last_battery_msg_.voltage_v >= this->fully_charged_voltage_v_) {
        return true;
      }
    }
    return this->BatteryVoltage() >= this->fully_charged_voltage_v_;
  }

  bool GzStateFresh() const
  {
    const auto last_state_ns = this->last_gz_state_steady_ns_.load();
    if (last_state_ns <= 0) {
      return false;
    }
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    return static_cast<double>(now_ns - last_state_ns) / 1e9 <= this->gz_state_timeout_s_;
  }

  bool LatchConfirmed() const
  {
    std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
    return this->LatchConfirmedLocked();
  }

  bool LatchConfirmedLocked() const
  {
    if (!this->latched_) {
      return false;
    }
    const auto last_state_ns = this->last_gz_state_steady_ns_.load();
    if (last_state_ns <= 0) {
      return false;
    }
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    return static_cast<double>(now_ns - last_state_ns) / 1e9 <= this->gz_state_timeout_s_;
  }

  void UpdateStateAndPower()
  {
    std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
    const auto now = this->now();
    const auto dt = std::max(0.001, (now - this->last_update_time_).seconds());
    this->last_update_time_ = now;

    const bool latch_confirmed = this->LatchConfirmedLocked();
    if (!latch_confirmed && (this->state_ == State::Latched ||
        this->state_ == State::Charging || this->state_ == State::FullyCharged))
    {
      this->state_ = State::ArmedToClose;
    }

    if (latch_confirmed && this->state_ == State::ArmedToClose) {
      this->state_ = State::Latched;
    }

    // Restarted while latched (the plugin keeps its latch): keep charging.
    if (latch_confirmed && this->state_ == State::Open && this->controller_ &&
      this->controller_->command() == safety::kCommandClose)
    {
      this->state_ = State::Latched;
    }

    if (latch_confirmed && this->state_ == State::Latched) {
      this->state_ = this->BatteryFull() ? State::FullyCharged : State::Charging;
    }

    if (this->state_ == State::Charging && this->BatteryFull()) {
      this->state_ = State::FullyCharged;
    }

    if (this->state_ == State::FullyCharged && !this->BatteryFull()) {
      this->state_ = State::Charging;
    }

    if (!latch_confirmed) {
      this->charging_power_w_ = 0.0;
      return;
    }

    double target_power_w = 0.0;
    if (this->state_ == State::Charging) {
      if (!this->require_px4_battery_for_charging_ || this->BatteryFresh()) {
        target_power_w = this->nominal_charging_power_w_;
      }
    } else if (this->state_ == State::FullyCharged) {
      target_power_w = this->trickle_power_w_;
    }

    const double ramp_time = std::max(1e-3, this->charging_ramp_time_s_);
    const double max_delta = this->max_charging_power_w_ * dt / ramp_time;
    const double delta = Clamp(target_power_w - this->charging_power_w_, -max_delta, max_delta);
    this->charging_power_w_ += delta;

    if (this->charging_power_w_ > 0.0 && this->charging_power_noise_std_w_ > 0.0) {
      this->charging_power_w_ += this->noise_(this->random_) * this->charging_power_noise_std_w_;
    }

    this->charging_power_w_ = Clamp(this->charging_power_w_, 0.0, this->max_charging_power_w_);
  }

  // The simulation: gripper state, charging power and PX4's simulated
  // battery charge input.
  void SimulationTick()
  {
    this->UpdateStateAndPower();

    bool latch_confirmed;
    double charging_power_w;
    {
      std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
      latch_confirmed = this->LatchConfirmedLocked();
      charging_power_w = this->charging_power_w_;
    }
    px4_msgs::msg::SimBatteryCharge charge;
    charge.timestamp = this->now().nanoseconds() / 1000;
    charge.charging_enabled = latch_confirmed && charging_power_w > 0.1;
    charge.charging_power_w = charge.charging_enabled ?
      static_cast<float>(charging_power_w) : 0.0f;
    this->px4_charge_pub_->publish(charge);
  }

  // The board's status, at the board's rate.
  void PublishStatus()
  {
    State state;
    bool latched;
    double charging_power_w;
    {
      std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
      state = this->state_;
      latched = this->latched_;
      charging_power_w = this->charging_power_w_;
    }

    magnetic_charger_gripper_interfaces::msg::GripperStatus gripper_status;
    const bool gazebo_latched = this->LatchConfirmed();
    bool drop_gazebo_latch = false;
    bool fault_active = false;
    bool fault_charging = false;
    bool latch_confirmed = gazebo_latched;
    {
      std::lock_guard<std::mutex> lock(this->gz_state_mutex_);
      this->false_latch_fault_.Configure(this->get_parameter("fault_false_latch").as_string());
      drop_gazebo_latch = this->false_latch_fault_.OnFrame(gazebo_latched);
      fault_active = this->false_latch_fault_.active();
      fault_charging = this->false_latch_fault_.ReportCharging();
      latch_confirmed = this->false_latch_fault_.ReportedClosed(gazebo_latched);
      if (drop_gazebo_latch) {
        this->latched_ = false;
        this->charging_power_w_ = 0.0;
      }
    }
    if (drop_gazebo_latch) {
      RCLCPP_WARN(
        this->get_logger(),
        "FAULT fault_false_latch=%s: dropping the Gazebo latch (nothing holds the vehicle) and reporting a "
        "false latch.", this->get_parameter("fault_false_latch").as_string().c_str());
      this->SendGzCommand("open");
    }
    if (fault_active) {
      charging_power_w = fault_charging ? this->nominal_charging_power_w_ : 0.0;
      state = fault_charging ? State::Charging : State::ArmedToClose;
    }
    gripper_status.gripper_status =
      latch_confirmed ?
      magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_CLOSED :
      magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_OPEN;
    // A board status frame only with a fresh Gazebo latch state; without one
    // the published OPEN says nothing and the commanded state is not set.
    if (this->GzStateFresh()) {
      this->controller_->BoardFrame(gripper_status.gripper_status, MonotonicSeconds());
    }
    this->gripper_status_pub_->publish(gripper_status);
    this->PublishCommandedStateIfDirty();

    std_msgs::msg::Float32 battery_voltage;
    battery_voltage.data = static_cast<float>(this->BatteryVoltage());
    this->battery_voltage_pub_->publish(battery_voltage);
    std_msgs::msg::Bool battery_source_fresh;
    battery_source_fresh.data =
      this->BatteryFresh() && this->last_battery_msg_.voltage_v > 0.0f;
    this->battery_source_fresh_pub_->publish(battery_source_fresh);

    std_msgs::msg::Float32 charging_power;
    charging_power.data = static_cast<float>(charging_power_w);
    this->charging_power_pub_->publish(charging_power);

    magnetic_charger_gripper_interfaces::msg::ChargerStatus charger_status;
    if (state == State::FullyCharged) {
      charger_status.charger_status =
        magnetic_charger_gripper_interfaces::msg::ChargerStatus::CHARGER_STATUS_FULLY_CHARGED;
    } else if (state == State::Charging && charging_power_w > 0.1) {
      charger_status.charger_status =
        magnetic_charger_gripper_interfaces::msg::ChargerStatus::CHARGER_STATUS_CHARGING;
    } else {
      charger_status.charger_status =
        magnetic_charger_gripper_interfaces::msg::ChargerStatus::CHARGER_STATUS_DISABLED;
    }
    this->charger_status_pub_->publish(charger_status);

    magnetic_charger_gripper_interfaces::msg::ChargerOperatingMode mode;
    mode.operating_mode = latch_confirmed ?
      magnetic_charger_gripper_interfaces::msg::ChargerOperatingMode::OPERATING_MODE_1 :
      magnetic_charger_gripper_interfaces::msg::ChargerOperatingMode::OPERATING_MODE_OPEN;
    this->charger_operating_mode_pub_->publish(mode);

    ++this->status_publish_count_;
    if (this->status_publish_count_ <= 3) {
      RCLCPP_INFO(
        this->get_logger(), "Published simulated gripper status sample %lu: latched=%s state=%u",
        static_cast<unsigned long>(this->status_publish_count_),
        latched ? "true" : "false",
        static_cast<unsigned>(gripper_status.gripper_status));
    }
  }

  void DestroyBenchInterlock()
  {
    this->bench_interlock_.reset();
    this->bench_interlock_loader_.reset();
  }

  State state_{State::Open};
  bool triggered_{false};
  bool latched_{false};
  bool last_logged_armed_{false};
  bool last_logged_triggered_{false};
  bool last_logged_latched_{false};
  int64_t last_gz_log_steady_ns_{0};
  std::string latched_conductor_id_;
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
  std::uint64_t status_publish_count_{0};
  px4_msgs::msg::BatteryStatus last_battery_msg_{};
  rclcpp::Time last_battery_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  std::string px4_battery_status_topic_;
  std::string px4_battery_charge_topic_;
  std::string gz_command_topic_;
  std::string gz_state_topic_;
  double gz_state_timeout_s_{1.0};
  std::atomic<int64_t> last_gz_state_steady_ns_{0};
  gz::transport::Node gz_node_;
  gz::transport::Node::Publisher gz_command_pub_;
  std::mutex gz_command_mutex_;
  std::atomic_bool gz_bridge_initializing_{false};
  std::atomic_bool gz_bridge_ready_{false};
  std::mt19937 random_{std::random_device{}()};
  std::normal_distribution<double> noise_{0.0, 1.0};

  rclcpp_lifecycle::LifecyclePublisher<magnetic_charger_gripper_interfaces::msg::GripperStatus>::SharedPtr
    gripper_status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32>::SharedPtr battery_voltage_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr battery_source_fresh_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32>::SharedPtr charging_power_pub_;
  rclcpp_lifecycle::LifecyclePublisher<magnetic_charger_gripper_interfaces::msg::ChargerStatus>::SharedPtr
    charger_status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<magnetic_charger_gripper_interfaces::msg::ChargerOperatingMode>::SharedPtr
    charger_operating_mode_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::SimBatteryCharge>::SharedPtr px4_charge_pub_;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr px4_battery_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sim_state_pub_;
  rclcpp::Service<magnetic_charger_gripper_interfaces::srv::GripperCommand>::SharedPtr gripper_command_srv_;
  rclcpp::Service<magnetic_charger_gripper_interfaces::srv::GripperBenchOpen>::SharedPtr bench_open_srv_;
  rclcpp_lifecycle::LifecyclePublisher<magnetic_charger_gripper_interfaces::msg::GripperCommandState>::SharedPtr
    gripper_commanded_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPositionSetpoint>::SharedPtr position_setpoint_sub_;
  safety::Px4State px4_;
  std::unique_ptr<safety::GripperController> controller_;
  // The interlock before its loader: the loader must outlive the instance.
  std::unique_ptr<pluginlib::ClassLoader<BenchInterlock>> bench_interlock_loader_;
  std::shared_ptr<BenchInterlock> bench_interlock_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr sim_timer_;
  rclcpp::TimerBase::SharedPtr command_timer_;
  rclcpp::TimerBase::SharedPtr commanded_state_timer_;
};

}  // namespace magnetic_charger_gripper_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<magnetic_charger_gripper_sim::SimChargerGripperNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
