#ifndef JETANK_MOTOR_CONTROL__CMD_SANITIZE_HPP_
#define JETANK_MOTOR_CONTROL__CMD_SANITIZE_HPP_

#include <cmath>

namespace jetank_motor_control
{

struct SanitizedCmd
{
  bool valid;
  double linear;
  double angular;
};

// std::min/std::max pass NaN through as the limit, which turns a NaN command
// into full speed. A non-finite linear.x or angular.z is invalid: both outputs
// are forced to 0 and the caller treats it as a stop.
inline SanitizedCmd sanitize_cmd(double linear_x, double angular_z)
{
  if (!std::isfinite(linear_x) || !std::isfinite(angular_z)) {
    return {false, 0.0, 0.0};
  }
  return {true, linear_x, angular_z};
}

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__CMD_SANITIZE_HPP_
