#ifndef MOTOR_HPP
#define MOTOR_HPP

#include <cstddef>
#include <cstdint>
#include "rclcpp/rclcpp.hpp"

class Motor
{
public:
  // pwm_frequency [Hz] is clamped to the PCA9685 range (24-1526 Hz). Both motors share
  // one PCA9685, so the last constructed Motor wins; pass the same value to both.
  Motor(
    rclcpp::Logger logger, int motor_num, double alpha = 1.0, double beta = 0.0,
    int pwm_frequency = 1600);
  ~Motor();

  // Owns an I2C file descriptor; copying would double-close it. Held via
  // std::unique_ptr in RobotController, so it is never copied — make that explicit.
  Motor(const Motor &) = delete;
  Motor & operator=(const Motor &) = delete;

  // False when the I2C bus could not be opened or the PCA9685 could not be
  // configured (e.g. MODE1 unreadable). A motor that is not ok must not be driven.
  bool ok() const {return ok_;}

  void setValue(double value);
  // Signed duty in [-1, 1], already trimmed by the caller (see duty_map.hpp).
  // Quantised to byte = int(255 * |duty|); byte 0 routes to stop() (PWM full-off).
  // On a change of direction the order is: PWM full-off, clear the pin that turns
  // off, set the other pin, write the new PWM; the two direction pins are never
  // high together. Returns true only if every I2C write succeeded.
  bool setDuty(double duty);
  // PWM full-off and both direction pins low. Every write is attempted; returns
  // true only if all of them succeeded.
  bool stop();

private:
  rclcpp::Logger logger_;
  int motor_num_, pwm_pin, fwd_pin, rev_pin;
  int aux_fwd_ = -1, aux_rev_ = -1;  // second drive path on channels 0-3
  double alpha_, beta_;
  int i2c_fd_;
  bool ok_ = false;
  // Direction the pins were last driven to: -1 reverse, 0 stopped, +1 forward,
  // kDirUnknown after a failed write (the next setDuty redoes the full sequence).
  static constexpr int kDirUnknown = 2;
  int dir_ = kDirUnknown;
  // True once the PCA9685 MODE1 AI (auto-increment, 0x20) bit is verified set;
  // enables 5-byte burst transfers in setPWM. False falls back to per-register writes.
  bool auto_increment_ = false;

  bool openI2C();
  bool writeRegister(uint8_t reg, uint8_t value);
  bool writeRegisters(uint8_t reg, const uint8_t * data, size_t len);
  bool readRegister(uint8_t reg, uint8_t & value);

  void resetPCA9685();
  void setPWMFreq(double freq);
  bool setPWM(int channel, int on, int off);
  bool setPin(int pin, int value);
  void setState(int value, int speed);
};

#endif
