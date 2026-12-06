// Yaw rate for open-loop odometry from the IMU gyro (pure, no ROS).
//
// The robot has no wheel encoders, so odometry integrates the commanded yaw
// rate. The gyro measures the real rotation instead. The gyro axes are the raw
// chip axes, so the yaw axis is taken from gravity: yaw rate = dot(gyro - bias,
// up), where `up` is the normalised accelerometer mean measured at rest.
//
// Contract (rules R1-R9) is documented in
// src/jetank_ros_main/plans/slam-drift-imu-yaw-plan.md. Times are seconds on
// the steady clock. The class is not thread-safe (single-threaded executor).
#ifndef JETANK_MOTOR_CONTROL__ODOM_YAW_HPP_
#define JETANK_MOTOR_CONTROL__ODOM_YAW_HPP_

#include <cmath>
#include <limits>

namespace jetank_motor_control
{

struct Vec3
{
  double x, y, z;
};

struct OdomYawParams
{
  double stale_timeout_s = 0.2;
  double settle_s = 0.5;               // stationary this long before samples calibrate
  int calib_samples = 100;             // window length, ~1 s at 100 Hz
  double ema_alpha = 0.002;            // bias/up EMA after calibration (~5 s at 100 Hz)
  double accel_min = 8.5, accel_max = 11.0;  // m/s^2, plausible gravity norm
  double window_gate_rad_s = 0.15;     // |gyro| limit for samples in a calibration window
  double window_std_max_rad_s = 0.01;  // per-axis gyro std limit of a window
  double still_gate_rad_s = 0.03;      // |gyro - bias| limit for EMA updates and the hold
  double recal_after_s = 5.0;          // stationary + gate-rejected this long -> new window
};

struct YawRate
{
  double rate;
  bool from_imu;
};

class OdomYaw
{
public:
  explicit OdomYaw(const OdomYawParams & p = OdomYawParams())
  : p_(p) {}

  // The since-time is set only on a false -> true change (R2).
  void setStationary(bool stationary, double t_s)
  {
    if (stationary != stationary_) {
      last_hold_ = false;  // R8: a hold never survives a stationary change
    }
    if (stationary && !stationary_) {
      since_ = t_s;
    }
    if (!stationary) {
      resetWindow();
      reject_active_ = false;
    }
    stationary_ = stationary;
  }

  void addSample(const Vec3 & gyro, const Vec3 & accel, double t_s)
  {
    if (!finite(gyro) || !finite(accel) || !std::isfinite(t_s)) {
      return;  // R1: a dropped sample does not refresh the stale timer
    }
    have_sample_ = true;
    last_t_ = t_s;

    const bool settled = isSettled(t_s);
    const double accel_norm = norm(accel);
    const bool accel_ok = accel_norm >= p_.accel_min && accel_norm <= p_.accel_max;
    const double gyro_norm = norm(gyro);

    // Hold decision and projection use the calibration valid before this sample.
    const double dev = calibrated_ ? norm(sub(gyro, bias_)) : 0.0;
    const bool still = calibrated_ && settled && dev < p_.still_gate_rad_s;
    last_hold_ = still;
    last_value_ = calibrated_ ? dot(sub(gyro, bias_), up_) : 0.0;
    if (calibrated_) {
      sum_ += last_value_;
      ++count_;
    }

    bool collecting = !calibrated_;
    if (calibrated_ && settled) {
      if (still) {
        reject_active_ = false;  // R5/R9: a passing sample resets the rejection timer
        resetWindow();
        if (accel_ok) {
          emaUpdate(gyro, accel);
        }
      } else {
        if (!reject_active_) {
          reject_active_ = true;
          reject_since_ = t_s;
        }
        collecting = t_s - reject_since_ >= p_.recal_after_s - kEps;
      }
    }
    if (!collecting) {
      resetWindow();
      return;
    }

    // R3: window membership.
    if (!(settled && gyro_norm < p_.window_gate_rad_s && accel_ok)) {
      resetWindow();
      return;
    }
    win_n_ += 1;
    win_g_ = add(win_g_, gyro);
    win_g2_ = add(win_g2_, mul(gyro, gyro));
    win_a_ = add(win_a_, accel);
    if (win_n_ < p_.calib_samples) {
      return;
    }
    // R4: window complete.
    const double n = static_cast<double>(win_n_);
    const Vec3 mean = mul(win_g_, 1.0 / n);
    const double sx = stdev(win_g2_.x, mean.x, n);
    const double sy = stdev(win_g2_.y, mean.y, n);
    const double sz = stdev(win_g2_.z, mean.z, n);
    last_window_std_ = std::fmax(sx, std::fmax(sy, sz));
    if (last_window_std_ < p_.window_std_max_rad_s) {
      bias_ = mean;
      up_ = normalise(win_a_);
      if (calibrated_) {
        ++recals_;  // R9: swap bias and up together
      }
      calibrated_ = true;
      reject_active_ = false;
      sum_ = 0.0;
      count_ = 0;
      last_value_ = dot(sub(gyro, bias_), up_);
      last_hold_ = false;
    }
    resetWindow();
  }

  // Consumes the accumulator (R7).
  YawRate takeYawRate(double commanded_ang, double t_s)
  {
    if (!calibrated_ || !have_sample_ || (t_s - last_t_) > p_.stale_timeout_s) {
      sum_ = 0.0;
      count_ = 0;
      return {commanded_ang, false};
    }
    double rate = (count_ > 0) ? sum_ / static_cast<double>(count_) : last_value_;
    sum_ = 0.0;
    count_ = 0;
    if (stationary_ && last_hold_) {
      rate = 0.0;  // R8: zero-velocity hold
    }
    return {rate, true};
  }

  bool calibrated() const {return calibrated_;}
  int recalibrations() const {return recals_;}
  double lastWindowMaxStd() const {return last_window_std_;}
  Vec3 bias() const {return calibrated_ ? bias_ : Vec3{0.0, 0.0, 0.0};}
  Vec3 up() const {return calibrated_ ? up_ : Vec3{0.0, 0.0, 1.0};}

private:
  static constexpr double kEps = 1e-9;

  static bool finite(const Vec3 & v)
  {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
  }
  static Vec3 add(const Vec3 & a, const Vec3 & b) {return {a.x + b.x, a.y + b.y, a.z + b.z};}
  static Vec3 sub(const Vec3 & a, const Vec3 & b) {return {a.x - b.x, a.y - b.y, a.z - b.z};}
  static Vec3 mul(const Vec3 & a, const Vec3 & b) {return {a.x * b.x, a.y * b.y, a.z * b.z};}
  static Vec3 mul(const Vec3 & a, double s) {return {a.x * s, a.y * s, a.z * s};}
  static double dot(const Vec3 & a, const Vec3 & b) {return a.x * b.x + a.y * b.y + a.z * b.z;}
  static double norm(const Vec3 & a) {return std::sqrt(dot(a, a));}
  static Vec3 normalise(const Vec3 & a) {return mul(a, 1.0 / norm(a));}
  static double stdev(double sum_sq, double mean, double n)
  {
    return std::sqrt(std::fmax(0.0, sum_sq / n - mean * mean));
  }

  bool isSettled(double t_s) const
  {
    return stationary_ && (t_s - since_) >= p_.settle_s - kEps;
  }

  void resetWindow()
  {
    win_n_ = 0;
    win_g_ = win_g2_ = win_a_ = Vec3{0.0, 0.0, 0.0};
  }

  void emaUpdate(const Vec3 & gyro, const Vec3 & accel)
  {
    const double a = p_.ema_alpha;
    bias_ = add(mul(bias_, 1.0 - a), mul(gyro, a));
    up_ = normalise(add(mul(up_, 1.0 - a), mul(normalise(accel), a)));
  }

  OdomYawParams p_;
  bool stationary_ = false;
  double since_ = 0.0;

  bool calibrated_ = false;
  Vec3 bias_{0.0, 0.0, 0.0};
  Vec3 up_{0.0, 0.0, 1.0};
  int recals_ = 0;
  double last_window_std_ = std::numeric_limits<double>::quiet_NaN();

  int win_n_ = 0;
  Vec3 win_g_{0.0, 0.0, 0.0};
  Vec3 win_g2_{0.0, 0.0, 0.0};
  Vec3 win_a_{0.0, 0.0, 0.0};

  bool reject_active_ = false;
  double reject_since_ = 0.0;

  bool have_sample_ = false;
  double last_t_ = 0.0;
  double last_value_ = 0.0;
  bool last_hold_ = false;
  double sum_ = 0.0;
  int count_ = 0;
};

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__ODOM_YAW_HPP_
