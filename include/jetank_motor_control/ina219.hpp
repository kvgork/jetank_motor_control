// INA219 battery-monitor reader (read-only) and its pure decode helpers.
//
// The INA219 at 0x41 on I2C bus 7 is shared with the motor driver's bus. This
// reader opens its OWN file descriptor and only ever READS registers: each
// register read is a single I2C_RDWR transaction (write of the register
// pointer + repeated-start read of 2 bytes), so it can never interleave with
// another transaction on the bus. The config/calibration registers are never
// written; the chip's power-on configuration is used as it is.
#ifndef JETANK_MOTOR_CONTROL__INA219_HPP_
#define JETANK_MOTOR_CONTROL__INA219_HPP_

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace jetank_motor_control
{

constexpr uint8_t kIna219Addr = 0x41;
constexpr uint8_t kIna219RegShunt = 0x01;
constexpr uint8_t kIna219RegBus = 0x02;
constexpr double kPackMinPlausibleV = 6.0;
constexpr double kPackMaxPlausibleV = 13.5;

// Bus voltage register: bits 15..3 hold the value, LSB = 4 mV.
inline double ina219_bus_volts(uint16_t raw)
{
  return static_cast<double>(raw >> 3) * 0.004;
}

// Shunt voltage register: signed 16 bit, LSB = 10 uV. Returns millivolts.
inline double ina219_shunt_mv(uint16_t raw)
{
  return static_cast<double>(static_cast<int16_t>(raw)) * 0.010;
}

// A pack voltage outside [6.0, 13.5] V is a bus/read fault, not a low battery.
inline double plausible_pack_volts(double v)
{
  if (!std::isfinite(v) || v < kPackMinPlausibleV || v > kPackMaxPlausibleV) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return v;
}

// Median of the finite samples; NaN when there is none.
inline double median_finite(std::vector<double> samples)
{
  samples.erase(
    std::remove_if(
      samples.begin(), samples.end(), [](double s) {return !std::isfinite(s);}),
    samples.end());
  if (samples.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(samples.begin(), samples.end());
  const size_t n = samples.size();
  return (n % 2 == 1) ? samples[n / 2] : 0.5 * (samples[n / 2 - 1] + samples[n / 2]);
}

// Current in amperes from the shunt voltage [mV] and the shunt resistance [ohm].
// NaN when either is non-finite or the resistance is not positive.
inline double ina219_current_a(double shunt_mv, double shunt_ohms)
{
  if (!std::isfinite(shunt_mv) || !std::isfinite(shunt_ohms) || shunt_ohms <= 0.0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return shunt_mv * 1e-3 / shunt_ohms;
}

enum class ChargeState {kUnknown, kCharging, kDischarging};

// Charging when charge_sign * current_a is above the threshold, discharging
// when below -threshold, unknown otherwise (equality included) and whenever an
// input is unusable (charge_sign not +-1 means "not configured").
inline ChargeState classify_charge(double current_a, int charge_sign, double threshold_a)
{
  if (!std::isfinite(current_a) || (charge_sign != 1 && charge_sign != -1) ||
    !std::isfinite(threshold_a) || threshold_a < 0.0)
  {
    return ChargeState::kUnknown;
  }
  const double c = charge_sign * current_a;
  if (c > threshold_a) {
    return ChargeState::kCharging;
  }
  if (c < -threshold_a) {
    return ChargeState::kDischarging;
  }
  return ChargeState::kUnknown;
}

// Switches the output only after 3 consecutive identical inputs.
struct ChargeDebounce
{
  ChargeState update(ChargeState s)
  {
    if (s == candidate) {
      ++count;
    } else {
      candidate = s;
      count = 1;
    }
    if (count >= 3) {
      out = s;
    }
    return out;
  }

  ChargeState out = ChargeState::kUnknown;
  ChargeState candidate = ChargeState::kUnknown;
  int count = 0;
};

class Ina219
{
public:
  explicit Ina219(std::string dev = "/dev/i2c-7", uint8_t addr = kIna219Addr)
  : dev_(std::move(dev)), addr_(addr) {}

  ~Ina219() {closeFd();}
  Ina219(const Ina219 &) = delete;
  Ina219 & operator=(const Ina219 &) = delete;

  // Raw 16-bit register (big-endian on the wire). false on any failure; the
  // descriptor is dropped so the next call reopens it.
  bool readReg(uint8_t reg, uint16_t & out)
  {
    if (fd_ < 0) {
      fd_ = ::open(dev_.c_str(), O_RDWR | O_CLOEXEC);
      if (fd_ < 0) {
        return false;
      }
    }
    uint8_t buf[2] = {0, 0};
    i2c_msg msgs[2];
    msgs[0].addr = addr_;
    msgs[0].flags = 0;
    msgs[0].len = 1;
    msgs[0].buf = &reg;
    msgs[1].addr = addr_;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len = 2;
    msgs[1].buf = buf;
    i2c_rdwr_ioctl_data data;
    data.msgs = msgs;
    data.nmsgs = 2;
    if (::ioctl(fd_, I2C_RDWR, &data) < 0) {
      closeFd();
      return false;
    }
    out = static_cast<uint16_t>((buf[0] << 8) | buf[1]);
    return true;
  }

  // Bus voltage in volts, NaN on a read failure (plausibility is separate).
  double readBusVolts()
  {
    uint16_t raw = 0;
    return readReg(kIna219RegBus, raw) ? ina219_bus_volts(raw) :
           std::numeric_limits<double>::quiet_NaN();
  }

  // Shunt voltage in millivolts, NaN on a read failure.
  double readShuntMv()
  {
    uint16_t raw = 0;
    return readReg(kIna219RegShunt, raw) ? ina219_shunt_mv(raw) :
           std::numeric_limits<double>::quiet_NaN();
  }

private:
  void closeFd()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  std::string dev_;
  uint8_t addr_;
  int fd_ = -1;
};

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__INA219_HPP_
