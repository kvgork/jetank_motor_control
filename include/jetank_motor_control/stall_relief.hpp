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
/// against a stop). While stalled, goal_to_write() returns
/// present -/+ relief_ticks toward the commanded side EVERY cycle, so the
/// servo keeps a light force and follows a lost object down. Nothing is
/// latched in the servo: the moment the condition ends (error gone or the
/// commanded goal changed) the commanded goal is returned again.
/// The stalled decision is kept inside this object once made, so the relief
/// moving the jaw does not itself cancel the stall.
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
      if (error < p_.error_ticks || std::abs(commanded - stall_commanded_) > p_.error_ticks) {
        reset();
      }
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
    }
  }

  bool stalled() const {return stalled_;}

  /// Goal tick to write this cycle.
  int goal_to_write(int present, int commanded) const
  {
    if (!stalled_ || p_.relief_ticks <= 0 || commanded == present) {
      return commanded;
    }
    if (commanded > present) {
      return std::min(present + p_.relief_ticks, commanded);
    }
    return std::max(present - p_.relief_ticks, commanded);
  }

private:
  StallParams p_;
  bool armed_ = false;
  bool stalled_ = false;
  int ref_tick_ = 0;
  double ref_time_ = 0.0;
  int stall_commanded_ = 0;
};

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__STALL_RELIEF_HPP_
