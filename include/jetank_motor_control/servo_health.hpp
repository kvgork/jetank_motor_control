#ifndef JETANK_MOTOR_CONTROL__SERVO_HEALTH_HPP_
#define JETANK_MOTOR_CONTROL__SERVO_HEALTH_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace jetank_motor_control
{

/// Thresholds of the loss detection (all in steady-clock seconds).
struct ServoHealthConfig
{
  double warn_after_s = 0.3;    ///< name a servo in a warning once silent longer than this
  double fault_after_s = 1.0;   ///< read() ERROR once ANY servo is silent longer than this
  double warn_period_s = 2.0;   ///< minimum spacing of the warning per servo
};

enum class HealthFault
{
  NONE,
  SILENT,       ///< a servo has not answered a READ for > fault_after_s
  TORQUE_LOST   ///< a servo answered after a miss but its torque enable is off (reset)
};

struct HealthVerdict
{
  HealthFault fault = HealthFault::NONE;
  int servo = -1;         ///< index of the offending servo (-1 if none)
  double silent_s = 0.0;  ///< its silence (SILENT only)
};

/// Pure state machine for servo-bus loss detection. No I/O, time is injected
/// (steady-clock seconds as double), so every case is unit-testable.
///
/// Rules (F3.2):
///  - only READ misses count; a write is a miss only on a local TX failure
///    (a missing write reply is NOT a miss);
///  - silence is measured on the steady clock since the last good read, so a
///    cycle stretched by reply timeouts cannot hide a dead bus behind a cycle
///    count;
///  - after ANY miss the servo is "pending torque check": goal writes stay
///    suppressed until the driver has read torque enable (reg 40) and fed it
///    to on_torque_state(). A servo whose torque is off is TORQUE_LOST (fault);
///    this class never asks for torque to be re-enabled.
class ServoHealth
{
public:
  ServoHealth() = default;
  explicit ServoHealth(std::size_t n, ServoHealthConfig cfg = {}) {configure(n, cfg);}

  void configure(std::size_t n, ServoHealthConfig cfg = {})
  {
    cfg_ = cfg;
    servos_.assign(n, Servo{});
  }

  /// (Re)start detection: every servo counts as "seen" at `now`.
  void start(double now)
  {
    for (auto & s : servos_) {
      s = Servo{};
      s.last_good = now;
    }
  }

  std::size_t size() const {return servos_.size();}

  /// A complete good read (position, and the torque check if one was pending).
  /// Returns the steady-clock seconds since the previous good read.
  double on_read_ok(std::size_t i, double now, uint8_t err = 0)
  {
    Servo & s = servos_[i];
    const double dt = now - s.last_good;
    s.last_good = now;
    s.streak = 0;
    s.last_err = err;
    return dt;
  }

  /// A read that got no valid reply.
  void on_read_miss(std::size_t i)
  {
    Servo & s = servos_[i];
    ++s.streak;
    s.torque_pending = true;
  }

  /// Result of a goal/torque write. Only a local TX failure is a miss; a
  /// missing status reply (reply_received == false) is deliberately ignored.
  void on_write(std::size_t i, bool tx_ok, bool reply_received = true)
  {
    (void)reply_received;
    if (!tx_ok) {
      on_read_miss(i);
    }
  }

  /// Keep the status ERR byte of any reply.
  void note_err(std::size_t i, uint8_t err) {servos_[i].last_err = err;}

  bool torque_check_pending(std::size_t i) const {return servos_[i].torque_pending;}
  bool torque_lost(std::size_t i) const {return servos_[i].torque_lost;}

  /// Result of the reg-40 read that follows a miss.
  void on_torque_state(std::size_t i, bool enabled)
  {
    Servo & s = servos_[i];
    if (enabled) {
      s.torque_pending = false;
    } else {
      s.torque_lost = true;
    }
  }

  /// Goal writes are allowed only when no torque check is outstanding.
  bool write_allowed(std::size_t i) const
  {
    return !servos_[i].torque_pending && !servos_[i].torque_lost;
  }

  unsigned miss_streak(std::size_t i) const {return servos_[i].streak;}
  uint8_t last_err(std::size_t i) const {return servos_[i].last_err;}
  double age(std::size_t i, double now) const {return now - servos_[i].last_good;}

  /// True (and re-arms the throttle) when servo i is silent > warn_after_s and
  /// no warning was issued in the last warn_period_s.
  bool warn_due(std::size_t i, double now)
  {
    Servo & s = servos_[i];
    if (now - s.last_good <= cfg_.warn_after_s) {
      return false;
    }
    if (s.warned && now - s.last_warn < cfg_.warn_period_s) {
      return false;
    }
    s.warned = true;
    s.last_warn = now;
    return true;
  }

  HealthVerdict evaluate(double now) const
  {
    HealthVerdict v;
    for (std::size_t i = 0; i < servos_.size(); ++i) {
      if (servos_[i].torque_lost) {
        v.fault = HealthFault::TORQUE_LOST;
        v.servo = static_cast<int>(i);
        return v;
      }
    }
    for (std::size_t i = 0; i < servos_.size(); ++i) {
      const double silent = now - servos_[i].last_good;
      if (silent > cfg_.fault_after_s && silent > v.silent_s) {
        v.fault = HealthFault::SILENT;
        v.servo = static_cast<int>(i);
        v.silent_s = silent;
      }
    }
    return v;
  }

private:
  struct Servo
  {
    double last_good = 0.0;
    double last_warn = 0.0;
    unsigned streak = 0;
    uint8_t last_err = 0;
    bool torque_pending = false;
    bool torque_lost = false;
    bool warned = false;
  };

  ServoHealthConfig cfg_;
  std::vector<Servo> servos_;
};

/// Decode the SCS load register pair (60-61): sign-magnitude, bits 0-9 =
/// magnitude in 0.1 % units, bit 10 = direction. Returns signed percent.
inline double decode_servo_load_percent(uint16_t raw)
{
  const double magnitude = static_cast<double>(raw & 0x03FF) * 0.1;
  return (raw & 0x0400) ? -magnitude : magnitude;
}

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__SERVO_HEALTH_HPP_
