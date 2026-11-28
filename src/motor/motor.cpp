#include "motor.hpp"
#include "jetank_motor_control/duty_map.hpp"
#include "rclcpp/rclcpp.hpp"
#include <unistd.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#define PCA9685_ADDRESS 0x60
#define MODE1 0x00
#define MODE2  0x01
#define PRESCALE 0xFE
#define LED0_ON_L 0x06

// Bits
#define SLEEP 0x10
#define ALLCALL 0x01
#define AI 0x20      // MODE1 register auto-increment
#define OUTDRV 0x04

Motor::Motor(
  rclcpp::Logger logger, int motor_num, double alpha, double beta, int pwm_frequency)
: logger_(logger), motor_num_(motor_num), alpha_(alpha), beta_(beta), i2c_fd_(-1)
{
  RCLCPP_INFO(
    logger_, "Initializing motor %d with alpha=%.3f, beta=%.3f",
    motor_num_, alpha_, beta_);

  if (motor_num_ == 0) {
    pwm_pin = 8;
    fwd_pin = 9;
    rev_pin = 10;
    aux_fwd_ = 0;
    aux_rev_ = 1;
  } else {
    pwm_pin = 13;
    fwd_pin = 12;
    rev_pin = 11;
    aux_fwd_ = 3;
    aux_rev_ = 2;
  }


  try {
    if (!openI2C()) {
      throw std::runtime_error("Failed to open I2C connection");
    }
    ok_ = true;
    // Put this motor's own outputs in a known safe state before anything else
    // (a previous run may have left PWM/direction pins high).
    setPWM(pwm_pin, 0, 4096);
    setPin(fwd_pin, 0);
    setPin(rev_pin, 0);
    dir_ = 0;
    resetPCA9685();
    setPWMFreq(static_cast<double>(pwm_frequency));
    // Channels 0-3 carry a second drive path (left 0 fwd / 1 rev, right 3 fwd /
    // 2 rev), mirroring the PWM as the pre-F2 code did. Removing it (F2.1b)
    // stopped the right track after the 2026-11 rebuild, so it is required.
    setPWM(aux_fwd_, 0, 4096);
    setPWM(aux_rev_, 0, 4096);
    if (ok_) {
      RCLCPP_INFO(logger_, "Motor %d initialized successfully", motor_num_);
    }
  } catch (const std::runtime_error & e) {
    ok_ = false;
    RCLCPP_ERROR(logger_, "Motor %d initializing error: %s", motor_num_, e.what());
  }
}

Motor::~Motor()
{
  if (i2c_fd_ >= 0) {
    close(i2c_fd_);
  }
}

void Motor::setValue(double value)
{
  try {
    int mapped_value = static_cast<int>(255.0 * (alpha_ * value + beta_));
    int speed = std::min(std::max(std::abs(mapped_value), 0), 255);

    setState(mapped_value, speed);
    dir_ = kDirUnknown;  // legacy path does not track the direction
    RCLCPP_DEBUG(logger_, "Motor %d value setting, value = %f", motor_num_, value);
  } catch (...) {
    RCLCPP_WARN(logger_, "Motor %d value setting failed", motor_num_);
  }

}
void Motor::setState(int value, int speed)
{

  if (value == 0) {
    // Zero command == stopped: same full-off route as stop(), so the PWM
    // channel is never left at a stale duty.
    stop();
    return;
  }
  setPWM(pwm_pin, 0, speed * 16);
  if (value > 0) {
    setPin(fwd_pin, 1);
    setPin(rev_pin, 0);
    setPWM(aux_fwd_, 0, speed * 16);
    setPWM(aux_rev_, 0, 4096);
  } else if (value < 0) {
    setPin(fwd_pin, 0);
    setPin(rev_pin, 1);
    setPWM(aux_rev_, 0, speed * 16);
    setPWM(aux_fwd_, 0, 4096);
  } else {
    setPin(fwd_pin, 0);
    setPin(rev_pin, 0);
  }

}

bool Motor::setDuty(double duty)
{
  using namespace jetank_motor_control;
  const int byte = duty_to_byte(duty);
  if (byte == 0) {
    return stop();  // zero -> PWM full-off, direction pins low
  }
  const int want = (duty > 0.0) ? 1 : -1;
  if (want != dir_) {
    // Direction change (or unknown / from rest): never let both pins be high and
    // never drive the new duty before the pins have switched. Abort on the first
    // failure; dir_ stays unknown so the next call redoes the whole sequence.
    dir_ = kDirUnknown;
    const int off_pin = (want > 0) ? rev_pin : fwd_pin;
    const int on_pin = (want > 0) ? fwd_pin : rev_pin;
    if (!setPWM(pwm_pin, 0, 4096) || !setPWM(aux_fwd_, 0, 4096) ||
      !setPWM(aux_rev_, 0, 4096) || !setPin(off_pin, 0) || !setPin(on_pin, 1))
    {
      return false;
    }
    dir_ = want;
  }
  const int count = byte_to_pwm_count(byte);
  const int aux_on = (want > 0) ? aux_fwd_ : aux_rev_;
  return setPWM(pwm_pin, 0, count) && setPWM(aux_on, 0, count);
}

bool Motor::stop()
{
  bool ok = setPin(fwd_pin, 0);
  ok = setPin(rev_pin, 0) && ok;
  // Force the PWM channel fully off (LEDn_OFF_H bit 4 = full-off), in addition
  // to clearing the direction pins.
  ok = setPWM(pwm_pin, 0, 4096) && ok;
  ok = setPWM(aux_fwd_, 0, 4096) && ok;
  ok = setPWM(aux_rev_, 0, 4096) && ok;
  dir_ = ok ? 0 : kDirUnknown;
  return ok;
}

bool Motor::openI2C()
{
  const char * device = "/dev/i2c-7";
  i2c_fd_ = open(device, O_RDWR);
  if (i2c_fd_ < 0) {
    RCLCPP_ERROR(logger_, "Failed to open I2C device, while running motor %d", motor_num_);
    return false;
  }

  if (ioctl(i2c_fd_, I2C_SLAVE, PCA9685_ADDRESS) < 0) {
    RCLCPP_ERROR(logger_, "Failed to set I2C address, while running motor %d", motor_num_);
    close(i2c_fd_);
    i2c_fd_ = -1;
    return false;
  }

  RCLCPP_INFO(logger_, "I2C successful, while running motor %d", motor_num_);
  return true;
}

bool Motor::writeRegister(uint8_t reg, uint8_t value)
{
  if (i2c_fd_ < 0) {
    RCLCPP_ERROR(logger_, "I2C not initialized");
    return false;
  }

  uint8_t buffer[2] = {reg, value};
  int result = write(i2c_fd_, buffer, 2);
  if (result != 2) {
    RCLCPP_ERROR(logger_, "I2C write failed: reg=0x%02X, value=0x%02X", reg, value);
    return false;
  }
  return true;
}

bool Motor::writeRegisters(uint8_t reg, const uint8_t * data, size_t len)
{
  if (i2c_fd_ < 0) {
    RCLCPP_ERROR(logger_, "I2C not initialized");
    return false;
  }

  uint8_t buffer[8];
  if (len + 1 > sizeof(buffer)) {
    RCLCPP_ERROR(logger_, "I2C burst too long: %zu bytes", len);
    return false;
  }
  buffer[0] = reg;
  std::memcpy(buffer + 1, data, len);
  const ssize_t result = write(i2c_fd_, buffer, len + 1);
  if (result != static_cast<ssize_t>(len + 1)) {
    RCLCPP_ERROR(logger_, "I2C burst write failed: reg=0x%02X, len=%zu", reg, len);
    return false;
  }
  return true;
}

bool Motor::readRegister(uint8_t reg, uint8_t & value)
{
  if (write(i2c_fd_, &reg, 1) != 1) {
    return false;
  }

  if (read(i2c_fd_, &value, 1) != 1) {
    return false;
  }

  return true;
}

void Motor::resetPCA9685()
{
  // Reset sequence
  writeRegister(MODE1, 0x00);    // Clear all bits first
  usleep(1000);

  // Wake up and enable register auto-increment (AI, 0x20) so setPWM can burst
  // all four LEDn registers in a single I2C transaction.
  writeRegister(MODE1, ALLCALL | AI);
  usleep(1000);

  // Read current mode
  uint8_t mode1 = 0;
  readRegister(MODE1, mode1);

  // Clear sleep bit (wake up)
  mode1 = mode1 & ~SLEEP;    // Clear sleep bit
  writeRegister(MODE1, mode1);
  usleep(1000);

  // Set output driver to totem pole
  writeRegister(MODE2, OUTDRV);
  usleep(1000);

  // Burst writes are only safe if AI is verifiably enabled; otherwise setPWM
  // keeps the single-register fallback.
  uint8_t verify = 0;
  auto_increment_ = readRegister(MODE1, verify) && (verify & AI) != 0;
  if (!auto_increment_) {
    RCLCPP_WARN(
      logger_, "PCA9685 auto-increment not confirmed; using single-register writes");
  }

  RCLCPP_INFO(logger_, "PCA9685 reset completed");
}

void Motor::setPWMFreq(double freq)
{
  const auto ps = jetank_motor_control::pwm_prescale(freq);
  const uint8_t prescale = static_cast<uint8_t>(ps.prescale);  // 3..255, cannot wrap
  RCLCPP_INFO(
    logger_, "PCA9685 PWM frequency: requested %.1f Hz%s, prescale %d, actual %.1f Hz",
    ps.requested_hz, ps.clamped ? " (clamped to 24-1526 Hz)" : "", ps.prescale, ps.actual_hz);

  uint8_t oldmode = 0;
  if (!readRegister(MODE1, oldmode)) {
    // Do not write MODE1 / PRESCALE blind: oldmode would be garbage.
    RCLCPP_ERROR(
      logger_, "Motor %d: cannot read PCA9685 MODE1; PWM frequency not configured, "
      "motor disabled", motor_num_);
    ok_ = false;
    return;
  }
  uint8_t newmode = (oldmode & 0x7F) | 0x10;

  writeRegister(MODE1, newmode);
  writeRegister(PRESCALE, prescale);
  writeRegister(MODE1, oldmode);
  usleep(500);
  writeRegister(MODE1, oldmode | 0x80);
}

bool Motor::setPWM(int channel, int on, int off)
{
  if (i2c_fd_ < 0) {
    return false;  // bus never opened; ok() already reports it
  }
  uint8_t reg = LED0_ON_L + 4 * channel;
  if (auto_increment_) {
    // MODE1 AI is enabled: write LEDn_ON_L..LEDn_OFF_H as one 5-byte transfer.
    const uint8_t data[4] = {
      static_cast<uint8_t>(on & 0xFF),
      static_cast<uint8_t>((on >> 8) & 0xFF),
      static_cast<uint8_t>(off & 0xFF),
      static_cast<uint8_t>((off >> 8) & 0xFF)};
    if (writeRegisters(reg, data, sizeof(data))) {
      return true;
    }
    // Burst failed; fall through to single-register writes.
  }
  bool ok = writeRegister(reg, on & 0xFF);
  ok = writeRegister(reg + 1, on >> 8) && ok;
  ok = writeRegister(reg + 2, off & 0xFF) && ok;
  ok = writeRegister(reg + 3, off >> 8) && ok;
  return ok;
}

bool Motor::setPin(int pin, int value)
{
  // Validate pin number
  if (pin < 0 || pin > 15) {
    RCLCPP_ERROR(logger_, "Invalid pin number: %d. Pin must be between 0 and 15", pin);
    return false;
  }

  // Validate value parameter
  if (value != 0 && value != 1) {
    RCLCPP_ERROR(logger_, "Invalid value: %d. Value must be 0 or 1", value);
    return false;
  }

  if (value == 0) {
    RCLCPP_DEBUG(logger_, "Set pin %d to LOW (0)", pin);
    return setPWM(pin, 0, 4096);
  }
  RCLCPP_DEBUG(logger_, "Set pin %d to HIGH (1)", pin);
  return setPWM(pin, 4096, 0);
}
