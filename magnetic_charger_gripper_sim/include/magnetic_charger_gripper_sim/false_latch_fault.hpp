#pragma once

#include <cstddef>
#include <string>

namespace magnetic_charger_gripper_sim {

/**
 * A false cable latch, for qualifying how a stack handles a board that reports
 * CLOSED while the gripper only touched the conductor (as observed on the real
 * board: CLOSED for one frame, then OPEN, CLOSED, OPEN; or for three frames,
 * then OPEN). The fault reproduces it in simulation, set at run time through
 * the simulated node's ROS parameter `fault_false_latch`:
 *
 * - "" (default): off;
 * - "flicker:<pattern>", e.g. "flicker:1010" or "flicker:1110": at the first
 *   Gazebo latch of an arm cycle the latch is dropped (nothing holds the
 *   vehicle) and the board reports the pattern, one character per 1 Hz frame
 *   ('1' CLOSED, '0' OPEN), with the charger DISABLED at 0 W;
 *   then OPEN;
 * - "held": at the first Gazebo latch of an arm cycle the latch is dropped
 *   but the board keeps reporting CLOSED with the charger CHARGING: a board
 *   whose latch reports do not mean the conductor carries the aircraft (the
 *   stack's own hold check must catch it).
 *
 * A "flicker" fault ends when its pattern has been reported (PatternDone);
 * "held" lasts until an OPEN. The Gazebo latch is not re-armed while the fault
 * is active; the next CLOSE after it re-arms it and starts a new arm cycle, in
 * which the fault fires again.
 */
class FalseLatchFault
{
public:
  enum class Mode { kOff, kFlicker, kHeld };

  /** Sets the fault from the parameter; a change ends an active fault. */
  void Configure(const std::string & spec)
  {
    if (spec == spec_) return;
    spec_ = spec;
    pattern_.clear();
    mode_ = Mode::kOff;
    if (spec.rfind("flicker:", 0) == 0) {
      for (const char c : spec.substr(8)) {
        if (c == '0' || c == '1') pattern_.push_back(c);
      }
      if (!pattern_.empty()) mode_ = Mode::kFlicker;
    } else if (spec == "held") {
      mode_ = Mode::kHeld;
    }
    active_ = false;
    consumed_ = false;
  }

  Mode mode() const { return mode_; }
  bool active() const { return active_; }

  /** A CLOSE request: a new arm cycle; the fault may fire again. */
  void OnCloseRequested()
  {
    active_ = false;
    consumed_ = false;
  }

  /** An OPEN was written: the fault ends. */
  void OnOpenWritten() { active_ = false; }

  /** The Gazebo latch may not be re-armed while the fault is active. */
  bool SuppressRearm() const { return active_; }

  /**
   * A 1 Hz board frame with the Gazebo latch state; returns true when the
   * Gazebo latch must be dropped now (the fault fires).
   */
  bool OnFrame(bool gazebo_latched)
  {
    if (active_) {
      ++frame_;
      return false;
    }
    if (mode_ == Mode::kOff || consumed_ || !gazebo_latched) return false;
    active_ = true;
    consumed_ = true;
    frame_ = 0;
    return true;
  }

  /** What the board reports in this frame (after OnFrame). */
  bool ReportedClosed(bool gazebo_latched) const
  {
    if (!active_) return gazebo_latched;
    if (mode_ == Mode::kHeld) return true;
    return frame_ < pattern_.size() && pattern_[frame_] == '1';
  }

  /** A flicker pattern has been reported completely (after OnFrame). */
  bool PatternDone() const {return active_ && mode_ == Mode::kFlicker && frame_ >= pattern_.size();}

  /** The fault ends (its pattern is done): the board reports the latch again. */
  void End() {active_ = false;}

  /** The charger reports CHARGING in this frame (only a "held" fault fakes it). */
  bool ReportCharging() const { return active_ && mode_ == Mode::kHeld; }

private:
  std::string spec_;
  std::string pattern_;
  Mode mode_ = Mode::kOff;
  bool active_ = false;
  bool consumed_ = false;
  std::size_t frame_ = 0;
};

}  // namespace magnetic_charger_gripper_sim
