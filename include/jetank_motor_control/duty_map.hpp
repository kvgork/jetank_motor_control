#ifndef JETANK_MOTOR_CONTROL__DUTY_MAP_HPP_
#define JETANK_MOTOR_CONTROL__DUTY_MAP_HPP_

// Pure forward map: body twist -> signed per-track PWM duty.  No ROS, no I2C,
// no state, so the whole contract is unit-testable (test/test_duty_map.cpp).
//
// Frozen contract (sim2real-test-plan.md, F2.2):
//   (0) Sanitise: non-finite input -> invalid, both duties 0 (the caller must
//       not refresh its watchdog).  See cmd_sanitize.hpp.
//   (1) Clamp the twist to max_linear/max_angular velocity, compute the wheel
//       speeds, then proportionally desaturate IN VELOCITY SPACE so the
//       fastest wheel does not exceed the wheel speed that corresponds to
//       max_duty:  v_cap = max_linear * (max_duty - i) / (1 - i)  (the
//       inverse of point (4) for the fastest wheel; for i = 0 this is
//       max_duty * max_linear, and with max_duty = 1 it is today's scaling).
//   (2) Mode: pure SPIN when |v| < 0.02 m/s and |w| > 0, else DRIVE.  Decided
//       on the clamped twist (before desaturation, which scales v and w alike).
//       Deliberate refinement: SPIN additionally requires the two wheel speeds
//       to have opposite signs (or one to be exactly zero).  With |v| just
//       under 0.02 and a small w both wheels still turn the same way, which is
//       a drive; without this the mode (and so the intercept used) would flap
//       at |v| = 0.02 although the tracks never reverse relative to each other.
//   (3) Floor: a wheel speed below min_wheel_speed_{straight,spin} of the
//       mode -> duty 0 for that track (default floor 0 = never).
//   (4) Forward map per track: sign * (i + (1 - i) * |v_wheel| / max_linear),
//       i = duty_intercept_{straight,spin}.  A zero wheel speed -> duty 0,
//       always, whatever alpha is.  max_linear is the straight-line speed at
//       100 % duty (extrapolated); max_duty caps what is used.
//   (5) Trim: x left_alpha / right_alpha per side, then |duty| is capped at
//       max_duty again (alpha > 1 must not exceed it).  beta does not exist
//       here (the node ignores it with one warning).
//   (6) Quantisation: byte = int(255 * duty), PWM count = byte * 16 of 4096.
//
// The breakaway kick wrapper is NOT part of this header (it needs time/state);
// it lives in robot_controller.cpp.

#include <algorithm>
#include <cmath>

#include "jetank_motor_control/cmd_sanitize.hpp"

namespace jetank_motor_control
{

// Applied-duty report layout, published by the node on
// /robot_controller/applied_duty as std_msgs/Float32MultiArray:
//   data[0] = left  duty, signed, post-trim, in [-1, 1]
//   data[1] = right duty, signed, post-trim, in [-1, 1]
//   data[2] = mode: 0 = drive, 1 = pure spin
//   data[3] = kick: 1 while a breakaway kick is applied to either track, else 0
// "Applied" means what was last written to the PCA9685 (quantised to
// int(255 * |duty|) / 255 on the wire, i.e. within 1 LSB of the report).
enum class DriveMode : int { kDrive = 0, kSpin = 1 };

constexpr double kSpinLinearThreshold = 0.02;  // m/s, point (2)
constexpr int kPwmCountsPerByte = 16;          // point (6): 255 * 16 = 4080 of 4096

struct DutyMapParams
{
  double track_width = 0.11;
  double max_linear_velocity = 1.0;   // m/s at 100 % duty
  double max_angular_velocity = 2.0;  // rad/s
  double max_duty = 1.0;
  double intercept_straight = 0.0;
  double intercept_spin = 0.0;
  double min_wheel_speed_straight = 0.0;  // m/s
  double min_wheel_speed_spin = 0.0;      // m/s
  double left_alpha = 1.0;
  double right_alpha = 1.0;
};

struct DutyCommand
{
  bool valid = false;
  DriveMode mode = DriveMode::kDrive;
  double left_duty = 0.0;    // signed, post-trim
  double right_duty = 0.0;
  double left_speed = 0.0;   // wheel speed after desaturation and floor [m/s]
  double right_speed = 0.0;
  bool left_floored = false;   // track forced to 0 by the floor, point (3)
  bool right_floored = false;
  double linear = 0.0;   // desaturated command twist (before floor), for odometry
  double angular = 0.0;
};

// Body twist of a (left, right) wheel-speed pair.
inline void twist_from_wheels(
  double left, double right, double track_width, double & linear, double & angular)
{
  linear = 0.5 * (left + right);
  angular = (track_width > 0.0) ? (right - left) / track_width : 0.0;
}

// Point (6): signed duty -> byte magnitude 0..255 (truncation, like today).
inline int duty_to_byte(double duty)
{
  const double m = std::fabs(duty) * 255.0;
  if (!(m >= 1.0)) {  // also catches NaN
    return 0;
  }
  return std::min(255, static_cast<int>(m));
}

inline int byte_to_pwm_count(int byte) {return byte * kPwmCountsPerByte;}

inline int duty_sign(double duty) {return (duty > 0.0) - (duty < 0.0);}

namespace detail
{
inline double clamp_intercept(double i)
{
  if (!std::isfinite(i) || i < 0.0) {
    return 0.0;
  }
  return std::min(i, 0.999);
}

// Point (4) for one wheel speed (signed); 0 -> 0.
inline double forward_duty(
  double v, double max_linear, double intercept, double alpha, double max_duty)
{
  if (v == 0.0 || !(max_linear > 0.0)) {
    return 0.0;
  }
  const double mag = std::fabs(v);
  double duty = intercept + (1.0 - intercept) * mag / max_linear;
  duty = std::min(duty, 1.0);
  duty = (v > 0.0) ? duty : -duty;
  duty *= alpha;
  // Cap after the trim: alpha > 1 must not push |duty| past max_duty (nor 1).
  const double cap = std::max(0.0, std::min(1.0, max_duty));
  duty = std::max(-cap, std::min(cap, duty));
  return std::isfinite(duty) ? duty : 0.0;
}
}  // namespace detail

inline DutyCommand map_twist(double linear_x, double angular_z, const DutyMapParams & p)
{
  DutyCommand out;

  // (0) sanitise
  const SanitizedCmd cmd = sanitize_cmd(linear_x, angular_z);
  if (!cmd.valid || !std::isfinite(p.track_width) || !std::isfinite(p.max_linear_velocity) ||
    !std::isfinite(p.max_angular_velocity) || !(p.max_linear_velocity > 0.0) ||
    !(p.max_angular_velocity > 0.0))
  {
    return out;  // valid = false, everything 0
  }
  out.valid = true;

  // (1) clamp, wheel speeds
  const double lin = std::max(-p.max_linear_velocity, std::min(p.max_linear_velocity, cmd.linear));
  const double ang =
    std::max(-p.max_angular_velocity, std::min(p.max_angular_velocity, cmd.angular));
  double left = lin - (ang * p.track_width / 2.0);
  double right = lin + (ang * p.track_width / 2.0);

  // (2) mode (needed for the intercept used by the desaturation cap)
  const bool opposite = (left<0.0 && right>0.0) || (left > 0.0 && right < 0.0) ||
    left == 0.0 || right == 0.0;
  out.mode = (std::fabs(lin) < kSpinLinearThreshold && ang != 0.0 && opposite) ?
    DriveMode::kSpin : DriveMode::kDrive;
  const bool spin = out.mode == DriveMode::kSpin;
  const double i = detail::clamp_intercept(spin ? p.intercept_spin : p.intercept_straight);

  // (1) proportional desaturation to the wheel speed of max_duty
  // Fail safe: a non-finite max_duty means no motion (the node rejects it too).
  double max_duty = std::isfinite(p.max_duty) ? std::min(1.0, p.max_duty) : 0.0;
  max_duty = std::max(0.0, max_duty);
  const double cap = p.max_linear_velocity * std::max(0.0, (max_duty - i) / (1.0 - i));
  double out_lin = lin;
  double out_ang = ang;
  const double max_wheel = std::max(std::fabs(left), std::fabs(right));
  if (max_wheel > cap) {
    // Same operation order as the pre-F2 code: left / max_wheel * cap.
    left = left / max_wheel * cap;
    right = right / max_wheel * cap;
    const double s = cap / max_wheel;
    out_lin = lin * s;
    out_ang = ang * s;
  }
  out.linear = out_lin;
  out.angular = out_ang;

  // (3) floor
  const double floor_v = spin ? p.min_wheel_speed_spin : p.min_wheel_speed_straight;
  if (left != 0.0 && std::fabs(left) < floor_v) {
    left = 0.0;
    out.left_floored = true;
  }
  if (right != 0.0 && std::fabs(right) < floor_v) {
    right = 0.0;
    out.right_floored = true;
  }
  out.left_speed = left;
  out.right_speed = right;

  // (4) + (5)
  out.left_duty = detail::forward_duty(left, p.max_linear_velocity, i, p.left_alpha, max_duty);
  out.right_duty = detail::forward_duty(right, p.max_linear_velocity, i, p.right_alpha, max_duty);
  return out;
}

// PCA9685 PWM frequency -> prescale register.  The chip's range is 24-1526 Hz
// (prescale 3..255); the requested value is clamped and the actual frequency
// is derived from the integer prescale, which cannot wrap a uint8.
struct PwmPrescale
{
  int prescale;
  double actual_hz;
  double requested_hz;
  bool clamped;
};

constexpr double kPcaOscHz = 25000000.0;
constexpr double kPwmMinHz = 24.0;
constexpr double kPwmMaxHz = 1526.0;

inline PwmPrescale pwm_prescale(double freq_hz)
{
  PwmPrescale r{};
  r.requested_hz = freq_hz;
  double f = std::isfinite(freq_hz) ? freq_hz : kPwmMaxHz;
  const double fc = std::max(kPwmMinHz, std::min(kPwmMaxHz, f));
  r.clamped = (fc != freq_hz);
  const double val = kPcaOscHz / (4096.0 * fc) - 1.0;
  int ps = static_cast<int>(std::floor(val + 0.5));
  ps = std::max(3, std::min(255, ps));
  r.prescale = ps;
  r.actual_hz = kPcaOscHz / (4096.0 * (ps + 1));
  return r;
}

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__DUTY_MAP_HPP_
