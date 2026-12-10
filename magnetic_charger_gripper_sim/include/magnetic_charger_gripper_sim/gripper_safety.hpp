// The simulated board's command state and OPEN gate.
//
// Mirrors the driver's rules (magnetic_charger_gripper
// magnetic_charger_gripper/gripper_safety.py; README.md) so a simulation
// exercises the same behaviour:
// - nothing is commanded before the first board status after (re)activation;
//   the first status since configure sets the commanded state
//   (CLOSED -> close, OPEN -> open);
// - CLOSE ("arm") is always accepted;
// - OPEN is refused unless the board reports OPEN (fresh), or PX4 reports the
//   aircraft armed and airborne with upward thrust of at least 70 % of its
//   hover thrust (fresh samples), or a bench override is in its window;
// - an accepted OPEN the board still reports CLOSED is withdrawn (back to
//   CLOSE) as soon as that gate stops holding;
// - the operator's override (Request(..., operator_override = true), an
//   operator's explicit Open and Close only) skips the OPEN gate with a
//   warning naming what it overrode; an overridden OPEN is never withdrawn and
//   stays commanded until a CLOSE. A node (re)start forgets it and adopts the
//   board's state.
// Times are seconds on a monotonic clock supplied by the caller.

#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace magnetic_charger_gripper_sim::gripper_safety
{

constexpr uint8_t kStatusOpen = 0;
constexpr uint8_t kStatusClosed = 1;
constexpr uint8_t kCommandUnknown = 0;
constexpr uint8_t kCommandOpen = 1;
constexpr uint8_t kCommandClose = 2;
constexpr uint8_t kBoardStatusUnknown = 255;
constexpr uint8_t kResponseSuccess = 0;
constexpr uint8_t kResponseInvalidCommand = 1;
constexpr uint8_t kResponseError = 2;
constexpr uint8_t kResponseRefused = 4;

constexpr double kBoardFrameMaxAgeS = 2.5;
// The board's OPEN opens the gate only when confirmed (the driver's gripper_safety.py).
constexpr int kBoardOpenConfirmFrames = 2;
constexpr double kBoardOpenConfirmSpanS = 0.9;
constexpr double kOpenConfirmTimeoutS = 2.5;
constexpr double kPx4StatusMaxAgeS = 2.5;
constexpr double kPx4LandMaxAgeS = 2.5;
constexpr double kPx4SetpointMaxAgeS = 1.0;
constexpr double kMinUpwardThrust = 0.15;
constexpr double kMinHoverThrustFraction = 0.7;
constexpr double kGravity = 9.80665;
constexpr double kBenchOpenWindowS = kOpenConfirmTimeoutS + 0.5;
constexpr uint8_t kArmingStateArmed = 2;

inline std::string Format(const char * format, double a, double b = 0.0)
{
  char buffer[160];
  std::snprintf(buffer, sizeof(buffer), format, a, b);
  return buffer;
}

struct Result
{
  uint8_t code;
  std::string message;
};

class Px4State
{
public:
  void OnVehicleStatus(uint8_t arming_state, double now)
  {
    arming_state_ = arming_state;
    status_time_ = now;
  }

  void OnLandDetected(bool landed, bool maybe_landed, bool ground_contact, bool freefall, double now)
  {
    landed_ = landed;
    maybe_landed_ = maybe_landed;
    ground_contact_ = ground_contact;
    freefall_ = freefall;
    land_time_ = now;
  }

  // NED: up is negative z.
  void OnPositionSetpoint(double thrust_z, double acceleration_z, double now)
  {
    thrust_up_ = -thrust_z;
    acceleration_up_ = -acceleration_z;
    setpoint_time_ = now;
  }

  std::optional<bool> Armed(double now) const
  {
    if (!status_time_ || now - *status_time_ > kPx4StatusMaxAgeS) {
      return std::nullopt;
    }
    return arming_state_ == kArmingStateArmed;
  }

  std::optional<std::string> FlightWithThrustProblem(double now) const
  {
    if (auto problem = StatusProblem(now)) {
      return problem;
    }
    if (arming_state_ != kArmingStateArmed) {
      return std::string("PX4 reports the aircraft disarmed");
    }
    if (auto problem = LandProblem(now)) {
      return problem;
    }
    if (landed_) {return std::string("PX4 reports the aircraft landed");}
    if (maybe_landed_) {return std::string("PX4 reports the aircraft maybe landed");}
    if (ground_contact_) {return std::string("PX4 reports the aircraft in ground contact");}
    if (freefall_) {return std::string("PX4 reports the aircraft in free fall");}
    if (!setpoint_time_) {
      return std::string("no PX4 thrust setpoint (vehicle_local_position_setpoint) received");
    }
    if (now - *setpoint_time_ > kPx4SetpointMaxAgeS) {
      return Format("PX4 thrust setpoint is %.1f s old", now - *setpoint_time_);
    }
    if (!std::isfinite(thrust_up_)) {
      return std::string("PX4 thrust setpoint is not finite");
    }
    if (thrust_up_ < kMinUpwardThrust) {
      return Format("PX4 commands upward thrust %.2f, below %.2f", thrust_up_, kMinUpwardThrust);
    }
    if (!std::isfinite(acceleration_up_)) {
      return std::string("PX4 acceleration setpoint is not finite, so its hover thrust is unknown");
    }
    const double ratio = 1.0 + acceleration_up_ / kGravity;
    if (ratio < kMinHoverThrustFraction) {
      if (ratio <= 0.05) {
        return Format("PX4 commands %.1f m/s² upward acceleration (no flight thrust)", acceleration_up_);
      }
      return Format(
        "PX4 commands upward thrust %.2f, below 70%% of its hover thrust %.2f",
        thrust_up_, thrust_up_ / ratio);
    }
    return std::nullopt;
  }

  std::optional<std::string> DisarmedAndLandedProblem(double now) const
  {
    if (auto problem = StatusProblem(now)) {
      return problem;
    }
    if (arming_state_ == kArmingStateArmed) {
      return std::string("PX4 reports the aircraft armed");
    }
    if (auto problem = LandProblem(now)) {
      return problem;
    }
    if (!landed_) {
      return std::string("PX4 does not report the aircraft landed");
    }
    return std::nullopt;
  }

private:
  std::optional<std::string> StatusProblem(double now) const
  {
    if (!status_time_) {return std::string("no PX4 vehicle status received");}
    if (now - *status_time_ > kPx4StatusMaxAgeS) {
      return Format("PX4 vehicle status is %.1f s old", now - *status_time_);
    }
    return std::nullopt;
  }

  std::optional<std::string> LandProblem(double now) const
  {
    if (!land_time_) {return std::string("no PX4 land detector sample received");}
    if (now - *land_time_ > kPx4LandMaxAgeS) {
      return Format("PX4 land detector sample is %.1f s old", now - *land_time_);
    }
    return std::nullopt;
  }

  uint8_t arming_state_{0};
  std::optional<double> status_time_;
  bool landed_{false};
  bool maybe_landed_{false};
  bool ground_contact_{false};
  bool freefall_{false};
  std::optional<double> land_time_;
  double thrust_up_{NAN};
  double acceleration_up_{NAN};
  std::optional<double> setpoint_time_;
};

struct CommandedState
{
  uint8_t command;
  std::optional<double> last_command_time;
  uint8_t board_status;
  double board_frame_age_s;
  std::string last_refusal_reason;
};

class GripperController
{
public:
  // Sends "open" or "close"; returns false when it could not be sent.
  using Writer = std::function<bool(const std::string &)>;
  // level: 0 info, 1 warn, 2 error.
  using Logger = std::function<void(int, const std::string &)>;

  GripperController(Writer writer, const Px4State * px4, Logger logger, bool resend)
  : writer_(std::move(writer)), px4_(px4), logger_(std::move(logger)), resend_(resend) {}

  void LinkOpened(double) {link_up_ = true; frame_since_link_ = false; dirty_ = true;}
  void LinkClosed(double) {link_up_ = false; frame_since_link_ = false; dirty_ = true;}
  bool Ready() const {return link_up_ && frame_since_link_;}

  std::optional<uint8_t> BoardFreshStatus(double now) const
  {
    if (!board_status_ || !last_frame_time_ || now - *last_frame_time_ > kBoardFrameMaxAgeS) {
      return std::nullopt;
    }
    return board_status_;
  }

  /**
   * The board's OPEN, confirmed: kBoardOpenConfirmFrames consecutive fresh
   * OPEN frames over at least kBoardOpenConfirmSpanS (the real node's rule:
   * one frame is not trusted).
   */
  bool BoardOpenConfirmed(double now) const
  {
    return BoardFreshStatus(now) == kStatusOpen && open_run_since_ && last_frame_time_ &&
           open_run_frames_ >= kBoardOpenConfirmFrames &&
           *last_frame_time_ - *open_run_since_ >= kBoardOpenConfirmSpanS;
  }

  void BoardFrame(uint8_t status, double now)
  {
    const bool changed = !board_status_ || *board_status_ != status || !frame_since_link_;
    const bool gap = !last_frame_time_ || now - *last_frame_time_ > kBoardFrameMaxAgeS;
    if (status == kStatusOpen) {
      if (gap || !board_status_ || *board_status_ != kStatusOpen || !open_run_since_) {
        open_run_since_ = now;
        open_run_frames_ = 0;
      }
      ++open_run_frames_;
    } else {
      open_run_since_.reset();
      open_run_frames_ = 0;
    }
    board_status_ = status;
    last_frame_time_ = now;
    frame_since_link_ = true;
    if (changed) {dirty_ = true;}
    if (status != kStatusOpen && status != kStatusClosed) {
      return;
    }
    if (command_ == kCommandUnknown) {
      SetCommand(status == kStatusClosed ? kCommandClose : kCommandOpen, now);
      Log(0, std::string("adopted the board's state as the commanded state: ") +
        (command_ == kCommandClose ? "close (board reports CLOSED)" : "open (board reports OPEN)"));
      if (!resend_) {Send(command_, now);}
    }
    if (status == kStatusClosed) {
      if (command_ == kCommandOpen && !open_override_) {
        if (auto problem = OpenGateProblem(now, true)) {
          WithdrawOpen(*problem, now);
        }
      }
      if (px4_->Armed(now).value_or(false)) {
        cable_latch_in_flight_ = true;
      }
    } else {
      if (open_requested_at_) {
        Log(0, Format("the board reports OPEN %.2f s after the OPEN command", now - *open_requested_at_));
        open_requested_at_.reset();
        open_verification_failed_ = false;
        bench_until_.reset();
      }
      if (cable_latch_in_flight_ && !px4_->DisarmedAndLandedProblem(now)) {
        cable_latch_in_flight_ = false;
      }
    }
  }

  std::optional<std::string> OpenGateProblem(double now, bool include_bench = false) const
  {
    if (BoardOpenConfirmed(now)) {
      return std::nullopt;
    }
    if (include_bench && bench_until_ && now <= *bench_until_) {
      return std::nullopt;
    }
    auto problem = px4_->FlightWithThrustProblem(now);
    if (!problem) {
      return std::nullopt;
    }
    return BoardDescription(now) + " and " + *problem;
  }

  // operator_override: an operator's explicit Open or Close (the operator's decision).
  Result Request(uint8_t command, double now, bool operator_override = false)
  {
    if (command == kCommandClose) {
      open_requested_at_.reset();
      open_verification_failed_ = false;
      bench_until_.reset();
      SetCommand(kCommandClose, now);
      if (!Ready()) {
        const std::string message = "CLOSE recorded but not sent: " + NotReadyReason() +
          "; it is sent when the board reports";
        Log(1, message);
        return {kResponseError, message};
      }
      if (!Send(kCommandClose, now)) {
        return {kResponseError, "CLOSE could not be sent to the simulated board"};
      }
      return {kResponseSuccess, ""};
    }
    if (command == kCommandOpen) {
      if (!Ready()) {
        const std::string message = std::string(operator_override ? "operator " : "") + "OPEN not sent: " +
          NotReadyReason();
        Log(2, message);
        return {kResponseError, message};
      }
      if (operator_override) {
        return OperatorOpen(now);
      }
      if (auto problem = OpenGateProblem(now)) {
        return Refuse("OPEN refused: " + *problem);
      }
      return AcceptOpen(now);
    }
    return {kResponseInvalidCommand, "invalid gripper command"};
  }

  Result BenchOpen(const std::optional<std::string> & context_problem, double now)
  {
    if (!Ready()) {
      return {kResponseError, "bench OPEN not sent: " + NotReadyReason()};
    }
    auto problem = px4_->DisarmedAndLandedProblem(now);
    if (!problem && cable_latch_in_flight_) {
      problem = std::string(
        "the gripper latched while the aircraft was armed (a cable landing) and the aircraft has "
        "not been disarmed on the ground with the gripper OPEN since");
    }
    if (!problem) {
      problem = context_problem;
    }
    if (problem) {
      return Refuse("bench OPEN refused: " + *problem);
    }
    bench_until_ = now + kBenchOpenWindowS;
    Log(2, "BENCH OVERRIDE: OPEN commanded on a disarmed, landed aircraft.");
    return AcceptOpen(now);
  }

  void Tick(double now)
  {
    if (!Ready() || command_ == kCommandUnknown) {
      return;
    }
    if (command_ == kCommandOpen && BoardFreshStatus(now) != kStatusOpen) {
      if (auto problem = open_override_ ? std::optional<std::string>{} : OpenGateProblem(now, true)) {
        WithdrawOpen(*problem, now);
        return;
      }
      if (open_requested_at_ && !open_verification_failed_ &&
        now - *open_requested_at_ > kOpenConfirmTimeoutS)
      {
        open_verification_failed_ = true;
        last_refusal_reason_ = Format(
          "OPEN not confirmed: the board did not report OPEN within %.1f s of the OPEN command",
          kOpenConfirmTimeoutS);
        dirty_ = true;
        Log(2, last_refusal_reason_);
      }
    }
    if (bench_until_ && now > *bench_until_) {
      bench_until_.reset();
    }
    if (resend_) {
      Send(command_, now);
    }
  }

  CommandedState State(double now) const
  {
    const auto fresh = BoardFreshStatus(now);
    return CommandedState{
      command_, last_command_time_, fresh ? *fresh : kBoardStatusUnknown,
      last_frame_time_ ? now - *last_frame_time_ : -1.0, last_refusal_reason_};
  }

  bool TakeDirty()
  {
    const bool dirty = dirty_;
    dirty_ = false;
    return dirty;
  }

  uint8_t command() const {return command_;}
  bool open_override() const {return open_override_;}
  bool cable_latch_in_flight() const {return cable_latch_in_flight_;}
  const std::string & last_refusal_reason() const {return last_refusal_reason_;}

private:
  std::string BoardDescription(double now) const
  {
    if (!board_status_ || !last_frame_time_) {
      return "the board has reported no status";
    }
    if (now - *last_frame_time_ > kBoardFrameMaxAgeS) {
      return Format("the board's last status is %.1f s old", now - *last_frame_time_);
    }
    if (*board_status_ == kStatusClosed) {
      return "the board reports the gripper CLOSED (latched)";
    }
    return Format("the board reports status %.0f", *board_status_);
  }

  std::string NotReadyReason() const
  {
    return link_up_ ? "no status from the simulated board since (re)activation" :
           "the simulated charger/gripper is not active";
  }

  Result OperatorOpen(double now)
  {
    const auto problem = OpenGateProblem(now);
    const std::string message = problem ?
      "OPEN sent as an operator override (GUI); overrode: " + *problem :
      std::string("OPEN sent as an operator override (GUI); the OPEN gate holds");
    if (problem) {
      Log(1, "OPERATOR OVERRIDE: OPEN commanded from the GUI; overrode: " + *problem + ".");
    } else {
      Log(0, message + ".");
    }
    auto result = AcceptOpen(now, true);
    if (result.code == kResponseSuccess) {
      result.message = message;
    }
    return result;
  }

  Result AcceptOpen(double now, bool override_gate = false)
  {
    const bool board_open = BoardFreshStatus(now) == kStatusOpen;
    SetCommand(kCommandOpen, now);
    if (override_gate) {
      open_override_ = true;
    }
    if (board_open) {open_requested_at_.reset();} else {open_requested_at_ = now;}
    open_verification_failed_ = false;
    if (!Send(kCommandOpen, now)) {
      return {kResponseError, "OPEN could not be sent to the simulated board"};
    }
    Log(0, board_open ? "OPEN sent (board already OPEN)." : "OPEN sent.");
    return {kResponseSuccess, ""};
  }

  Result Refuse(const std::string & reason)
  {
    last_refusal_reason_ = reason;
    dirty_ = true;
    Log(2, reason);
    return {kResponseRefused, reason};
  }

  void WithdrawOpen(const std::string & problem, double now)
  {
    last_refusal_reason_ = "OPEN withdrawn before the board reported OPEN: " + problem;
    open_requested_at_.reset();
    bench_until_.reset();
    SetCommand(kCommandClose, now);
    Log(2, last_refusal_reason_ + ". Commanding CLOSE.");
    Send(kCommandClose, now);
  }

  void SetCommand(uint8_t command, double now)
  {
    if (command != command_) {
      last_command_time_ = now;
      dirty_ = true;
    }
    if (command != kCommandOpen) {
      // Only a CLOSE ends an operator's OPEN.
      open_override_ = false;
    }
    command_ = command;
  }

  bool Send(uint8_t command, double)
  {
    return writer_(command == kCommandOpen ? "open" : "close");
  }

  void Log(int level, const std::string & message) const
  {
    if (logger_) {logger_(level, message);}
  }

  Writer writer_;
  const Px4State * px4_;
  Logger logger_;
  bool resend_;
  uint8_t command_{kCommandUnknown};
  std::optional<double> last_command_time_;
  std::optional<uint8_t> board_status_;
  std::optional<double> last_frame_time_;
  std::optional<double> open_run_since_;
  int open_run_frames_ = 0;
  bool link_up_{false};
  bool frame_since_link_{false};
  std::optional<double> open_requested_at_;
  bool open_verification_failed_{false};
  std::optional<double> bench_until_;
  std::string last_refusal_reason_;
  bool cable_latch_in_flight_{false};
  // The commanded OPEN is the operator's override: never withdrawn.
  bool open_override_{false};
  bool dirty_{true};
};

}  // namespace magnetic_charger_gripper_sim::gripper_safety
