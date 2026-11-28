#ifndef JETANK_MOTOR_CONTROL__STALL_RELIEF_HPP_
#define JETANK_MOTOR_CONTROL__STALL_RELIEF_HPP_

#include <algorithm>
#include <cstdlib>

namespace jetank_motor_control
{

struct StallParams
{
  /// Ticks of relief written ahead of the present tick while stalled.
  /// 0 = watcher only (the flag is raised, the written goal is never changed).
  int relief_ticks = 0;
  /// Stall needs |commanded - present| >= error_ticks.
  int error_ticks = 3;
  /// ... with no motion for this long (steady-clock seconds of FRESH samples).
  double no_motion_s = 0.5;
  /// |present - reference| <= motion_ticks counts as "no motion" (1-tick jitter).
  int motion_ticks = 1;
};

/// Pure state machine: tracking stall detection + relief goal. Time is
/// injected (seconds), no I/O.
///
/// Stalled = the servo has a goal error but does not move (jaw on a sock or
/// against a stop). While stalled, goal_to_write() returns a relief goal
/// relief_ticks short of the present tick on the commanded side, so the servo
/// keeps a light force and follows a lost object toward the command. The
/// relief goal is MONOTONE toward the commanded value while stalled: it only
/// ever moves toward the command, so an outward push on the jaw (against the
/// command) cannot ratchet the goal away. If present moves away from the
/// command by more than error_ticks beyond the position where it stalled, the
/// stall is dropped and the commanded goal is written again (full force).
/// Nothing is latched in the servo: the moment the condition ends (error gone,
/// commanded goal changed by more than error_ticks, pushed away) the commanded
/// goal is returned again.
///
/// Timers advance only in on_sample() (fresh reads). on_miss() restarts them
/// and drops the stalled state (re-qualified after no_motion_s).
class StallRelief
{
public:
  StallRelief() = default;
  explicit StallRelief(const StallParams & p)
  : p_(p) {}

  void configure(const StallParams & p)
  {
    p_ = p;
    reset();
  }
  const StallParams & params() const {return p_;}
  bool relief_enabled() const {return p_.relief_ticks > 0;}

  void reset()
  {
    armed_ = false;
    stalled_ = false;
  }

  /// A read miss: no timer progress, restart from scratch.
  void on_miss() {reset();}

  /// A fresh sample: present tick, commanded goal tick, steady-clock seconds.
  void on_sample(int present, int commanded, double now)
  {
    const int error = std::abs(commanded - present);
    if (stalled_) {
      // dir_ = side of the command at stall time (+1 command above present).
      const int pushed_away = -dir_ * (present - stall_present_);
      if (
        error < p_.error_ticks || std::abs(commanded - stall_commanded_) > p_.error_ticks ||
        pushed_away > p_.error_ticks)
      {
        reset();
        return;
      }
      relief_goal_ = relief_formula(present, commanded);  // monotone toward command
      return;
    }
    if (error < p_.error_ticks) {
      armed_ = false;
      return;
    }
    if (!armed_ || std::abs(present - ref_tick_) > p_.motion_ticks) {
      armed_ = true;
      ref_tick_ = present;
      ref_time_ = now;
      return;
    }
    if (now - ref_time_ >= p_.no_motion_s) {
      stalled_ = true;
      stall_commanded_ = commanded;
      stall_present_ = present;
      dir_ = commanded > present ? 1 : -1;
      relief_goal_ = present + dir_ * p_.relief_ticks;  // first relief goal
    }
  }

  bool stalled() const {return stalled_;}

  /// Goal tick to write this cycle.
  int goal_to_write(int present, int commanded) const
  {
    if (!stalled_ || p_.relief_ticks <= 0 || commanded == present) {
      return commanded;
    }
    return relief_formula(present, commanded);
  }

private:
  /// closing (dir -1): max(commanded, min(last_relief, present - relief));
  /// opening (dir +1): min(commanded, max(last_relief, present + relief)).
  /// Idempotent for a fixed present, so on_sample() and goal_to_write() agree.
  int relief_formula(int present, int commanded) const
  {
    if (dir_ < 0) {
      return std::max(commanded, std::min(relief_goal_, present - p_.relief_ticks));
    }
    return std::min(commanded, std::max(relief_goal_, present + p_.relief_ticks));
  }

  StallParams p_;
  bool armed_ = false;
  bool stalled_ = false;
  int ref_tick_ = 0;
  double ref_time_ = 0.0;
  int stall_commanded_ = 0;
  int stall_present_ = 0;   // present tick at the moment the stall was declared
  int dir_ = -1;            // +1 command above present at stall time, -1 below
  int relief_goal_ = 0;     // last relief goal (monotone toward the command)
};

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__STALL_RELIEF_HPP_
