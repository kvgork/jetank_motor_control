#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "motor.hpp"
#include "jetank_motor_control/cmd_sanitize.hpp"
#include "jetank_motor_control/duty_map.hpp"
#include "jetank_motor_control/ina219.hpp"
#include "jetank_motor_control/odom_yaw.hpp"

namespace
{
using SteadyClock = std::chrono::steady_clock;
using SteadyTime = SteadyClock::time_point;

constexpr auto kTick = std::chrono::milliseconds(20);       // 50 Hz control tick
constexpr auto kWatchdog = std::chrono::milliseconds(1000);  // stop after this long without cmd
constexpr auto kRekickLockout = std::chrono::milliseconds(500);
constexpr auto kRefresh = std::chrono::milliseconds(1000);   // re-write unchanged outputs
constexpr int64_t kMaxBreakawayMs = 1000;
constexpr int kWriteFailLogThreshold = 5;                    // consecutive failures before ERROR
constexpr int kReportEveryTicks = 5;                         // applied_duty at 10 Hz when idle
// Battery: one reading per second = 50 ticks; the last kBatterySamples ticks of
// each cycle take one INA219 sample each (20 ms apart), the cycle ends with the
// median. A sample is one short I2C transaction, so no tick ever sleeps.
constexpr int kBatteryCycleTicks = 50;
constexpr int kBatterySamples = 5;

// Steady-clock seconds: the time base of OdomYaw.
double steadySeconds()
{
  return std::chrono::duration<double>(SteadyClock::now().time_since_epoch()).count();
}
}  // namespace

class RobotController : public rclcpp::Node
{
public:
  RobotController()
  : Node("robot_controller")
  {
    // Declare parameters
    this->declare_parameter<int>("left_motor", 0);
    this->declare_parameter<int>("right_motor", 1);
    this->declare_parameter<double>("left_motor_alpha", 1.0);
    this->declare_parameter<double>("right_motor_alpha", 1.0);
    // beta cannot be a deadband offset (it would move a track at a zero
    // command); the duty map ignores it. Kept declared so old configs load.
    this->declare_parameter<double>("left_motor_beta", 0.0);
    this->declare_parameter<double>("right_motor_beta", 0.0);
    this->declare_parameter<double>("track_width", 0.11);
    this->declare_parameter<double>("max_linear_velocity", 1.0);
    this->declare_parameter<double>("max_angular_velocity", 2.0);
    // Duty map (see jetank_motor_control/duty_map.hpp). All defaults reproduce
    // the pre-F2 behaviour.
    this->declare_parameter<double>("duty_intercept_straight", 0.0);
    this->declare_parameter<double>("duty_intercept_spin", 0.0);
    this->declare_parameter<double>("min_wheel_speed_straight", 0.0);
    this->declare_parameter<double>("min_wheel_speed_spin", 0.0);
    this->declare_parameter<double>("breakaway_duty_straight", 0.0);
    this->declare_parameter<double>("breakaway_duty_spin", 0.0);
    this->declare_parameter<int>("breakaway_ms", 0);
    this->declare_parameter<double>("max_duty", 1.0);
    this->declare_parameter<int>("pwm_frequency", 1600);
    // Open-loop odometry (no wheel encoders -> integrate commanded velocity).
    // This is the fast path that provides the odom->base_footprint TF the
    // mobile-grasp approach servo + grasp recovery require on hardware. It
    // drifts; replace with encoder/IMU/visual odometry for accuracy.
    this->declare_parameter<bool>("publish_odom", true);
    this->declare_parameter<std::string>("odom_frame", "odom");
    this->declare_parameter<std::string>("base_frame", "base_footprint");
    this->declare_parameter<double>("odom_rate", 30.0);
    this->declare_parameter<double>("odom_linear_scale", 1.0);
    // Yaw rate of the odometry from the IMU gyro (falls back to the commanded
    // yaw rate whenever the IMU is missing, stale or not yet calibrated).
    this->declare_parameter<bool>("use_imu_yaw", true);
    this->declare_parameter<std::string>("imu_topic", "/imu/data_raw");
    this->declare_parameter<double>("imu_stale_timeout", 0.2);
    // Battery current / charging status (INA219 shunt).
    this->declare_parameter<double>("ina219_shunt_ohms", 0.1);  // UNVERIFIED
    this->declare_parameter<int>("ina219_charge_sign", 0);      // 0 = not configured
    this->declare_parameter<double>("charge_current_threshold_a", 0.05);

    // Get parameters
    int left_motor = this->get_parameter("left_motor").as_int();
    int right_motor = this->get_parameter("right_motor").as_int();
    const double left_beta = this->get_parameter("left_motor_beta").as_double();
    const double right_beta = this->get_parameter("right_motor_beta").as_double();
    if (left_beta != 0.0 || right_beta != 0.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "left/right_motor_beta (%.3f / %.3f) are ignored: a non-zero beta would move a "
        "track at a zero command. Use duty_intercept_* / min_wheel_speed_* instead.",
        left_beta, right_beta);
    }

    map_.left_alpha = this->get_parameter("left_motor_alpha").as_double();
    map_.right_alpha = this->get_parameter("right_motor_alpha").as_double();
    map_.track_width = this->get_parameter("track_width").as_double();
    map_.max_linear_velocity = this->get_parameter("max_linear_velocity").as_double();
    map_.max_angular_velocity = this->get_parameter("max_angular_velocity").as_double();
    map_.max_duty = this->get_parameter("max_duty").as_double();
    map_.intercept_straight = this->get_parameter("duty_intercept_straight").as_double();
    map_.intercept_spin = this->get_parameter("duty_intercept_spin").as_double();
    map_.min_wheel_speed_straight = this->get_parameter("min_wheel_speed_straight").as_double();
    map_.min_wheel_speed_spin = this->get_parameter("min_wheel_speed_spin").as_double();
    breakaway_duty_straight_ = this->get_parameter("breakaway_duty_straight").as_double();
    breakaway_duty_spin_ = this->get_parameter("breakaway_duty_spin").as_double();
    breakaway_ms_ = this->get_parameter("breakaway_ms").as_int();
    if (breakaway_ms_ < 0 || breakaway_ms_ > kMaxBreakawayMs) {
      const int64_t clamped = std::max<int64_t>(
        0,
        std::min<int64_t>(kMaxBreakawayMs, breakaway_ms_));
      RCLCPP_WARN(
        this->get_logger(), "breakaway_ms=%ld out of range [0, %ld], using %ld",
        static_cast<long>(breakaway_ms_), static_cast<long>(kMaxBreakawayMs),
        static_cast<long>(clamped));
      breakaway_ms_ = clamped;
    }
    // Clamp as int64 before narrowing; the PCA9685 range clamp (24-1526 Hz) and its
    // warning live in pwm_prescale() / Motor.
    const int pwm_frequency = static_cast<int>(
      std::max<int64_t>(
        0,
        std::min<int64_t>(100000, this->get_parameter("pwm_frequency").as_int())));
    validateParams();

    publish_odom_ = this->get_parameter("publish_odom").as_bool();
    odom_frame_ = this->get_parameter("odom_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    double odom_rate = this->get_parameter("odom_rate").as_double();
    if (!std::isfinite(odom_rate) || odom_rate < 1.0 || odom_rate > 200.0) {
      odom_rate = bad("odom_rate (must be finite, 1-200)", odom_rate, 30.0);
    }
    odom_linear_scale_ = this->get_parameter("odom_linear_scale").as_double();
    if (!std::isfinite(odom_linear_scale_) || odom_linear_scale_ <= 0.0 || odom_linear_scale_ > 10.0) {
      odom_linear_scale_ = bad("odom_linear_scale (must be finite, 0-10)", odom_linear_scale_, 1.0);
    }
    use_imu_yaw_ = this->get_parameter("use_imu_yaw").as_bool();
    imu_topic_ = this->get_parameter("imu_topic").as_string();
    double imu_stale_timeout = this->get_parameter("imu_stale_timeout").as_double();
    if (!std::isfinite(imu_stale_timeout) || imu_stale_timeout <= 0.0 || imu_stale_timeout > 5.0) {
      imu_stale_timeout = bad("imu_stale_timeout (must be finite, 0-5 s)", imu_stale_timeout, 0.2);
    }
    jetank_motor_control::OdomYawParams yaw_params;
    yaw_params.stale_timeout_s = imu_stale_timeout;
    odom_yaw_ = jetank_motor_control::OdomYaw(yaw_params);

    ina219_shunt_ohms_ = this->get_parameter("ina219_shunt_ohms").as_double();
    const int64_t charge_sign = this->get_parameter("ina219_charge_sign").as_int();
    if (charge_sign == 1 || charge_sign == -1) {
      charge_sign_ = static_cast<int>(charge_sign);
    } else {
      if (charge_sign != 0) {
        RCLCPP_WARN(
          this->get_logger(), "Invalid ina219_charge_sign=%ld (must be -1, 0 or 1), using 0",
          static_cast<long>(charge_sign));
      }
      charge_sign_ = 0;
    }
    charge_threshold_a_ = this->get_parameter("charge_current_threshold_a").as_double();
    if (!std::isfinite(charge_threshold_a_) || charge_threshold_a_ < 0.0) {
      charge_threshold_a_ = bad("charge_current_threshold_a", charge_threshold_a_, 0.05);
    }

    // Alpha trim is applied by the duty map, so the Motors get the identity
    // (their own alpha/beta only matter for the legacy setValue()).
    left_motor_ = std::make_unique<Motor>(this->get_logger(), left_motor, 1.0, 0.0, pwm_frequency);
    right_motor_ = std::make_unique<Motor>(
      this->get_logger(), right_motor, 1.0, 0.0, pwm_frequency);

    motors_ok_ = left_motor_->ok() && right_motor_->ok();
    if (!motors_ok_) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Motor driver not available (left ok=%d, right ok=%d): I2C bus missing or PCA9685 "
        "not configurable. Motors will NOT be driven, applied_duty stays 0 and odometry "
        "does not move. Fix the bus and restart the node.",
        left_motor_->ok() ? 1 : 0, right_motor_->ok() ? 1 : 0);
    }

    stop();

    cmd_vel_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel",
      10,
      std::bind(&RobotController::cmdVelCallback, this, std::placeholders::_1)
    );

    status_publisher_ = this->create_publisher<std_msgs::msg::String>("robot_status", 10);
    applied_duty_publisher_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
      "/robot_controller/applied_duty", 10);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&RobotController::publishStatus, this)
    );

    // Single control tick: owns every PCA9685 write while running. The
    // callbacks only store the latest command. create_wall_timer runs on the
    // steady clock; the default single-threaded executor never runs the
    // callbacks and the tick concurrently, so no lock is needed.
    control_timer_ = this->create_wall_timer(
      kTick, std::bind(&RobotController::controlTick, this));

    // Battery readout (display only): its own timer and file descriptor, never
    // writes the INA219, never stops or limits anything.
    battery_publisher_ = this->create_publisher<sensor_msgs::msg::BatteryState>(
      "/battery_state", 10);
    battery_timer_ = this->create_wall_timer(
      kTick, std::bind(&RobotController::batteryTick, this));

    last_odom_steady_ = SteadyClock::now();

    if (publish_odom_) {
      odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      const auto odom_period =
        std::chrono::milliseconds(static_cast<int>(1000.0 / odom_rate));
      odom_timer_ = this->create_wall_timer(
        odom_period, std::bind(&RobotController::publishOdometry, this));
      RCLCPP_INFO(
        this->get_logger(),
        "Open-loop odometry enabled (%s -> %s @ %.0f Hz). NOTE: drifts; no encoders.",
        odom_frame_.c_str(), base_frame_.c_str(), odom_rate);
      if (use_imu_yaw_) {
        try {
          imu_subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, rclcpp::SensorDataQoS(),
            std::bind(&RobotController::imuCallback, this, std::placeholders::_1));
        } catch (const std::exception & e) {
          RCLCPP_ERROR(
            this->get_logger(),
            "Cannot subscribe to imu_topic '%s' (%s): use_imu_yaw disabled, odometry yaw "
            "stays commanded", imu_topic_.c_str(), e.what());
          use_imu_yaw_ = false;
        }
      }
      if (use_imu_yaw_) {
        RCLCPP_INFO(
          this->get_logger(),
          "use_imu_yaw=true: odometry yaw rate from the gyro on '%s' (calibrates at rest, "
          "falls back to the commanded yaw rate until then)", imu_topic_.c_str());
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "use_imu_yaw=false: odometry yaw is the commanded yaw rate");
      }
      imu_start_ = steadySeconds();
    }

    RCLCPP_INFO(this->get_logger(), "Robot controller initialized");
  }

  ~RobotController()
  {
    stop();
    RCLCPP_INFO(this->get_logger(), "Robot controller shutting down");
  }

  // Drive all outputs off. Called from main() after spin() returns (the
  // on_shutdown lambda must not capture the node, so the destructor may not
  // run before the process exits).
  void stopOutputs()
  {
    stop();
  }

private:
  // Per-track state for the breakaway kick wrapper and write de-duplication.
  struct Track
  {
    int prev_sign = 0;            // sign of the target at the previous tick
    bool kicking = false;
    SteadyTime kick_end{};
    bool has_kicked = false;
    SteadyTime last_kick_start{};
    bool written = false;
    int last_signed_byte = 0;     // what was last written (sign * byte)
    SteadyTime last_write{};
    int write_failures = 0;       // consecutive failed writes
  };

  double bad(const char * name, double v, double fallback)
  {
    RCLCPP_WARN(this->get_logger(), "Invalid %s=%g, using %g", name, v, fallback);
    return fallback;
  }

  void validateParams()
  {
    if (!(std::isfinite(map_.track_width) && map_.track_width > 0.0)) {
      map_.track_width = bad("track_width", map_.track_width, 0.11);
    }
    if (!(std::isfinite(map_.max_linear_velocity) && map_.max_linear_velocity > 0.0)) {
      map_.max_linear_velocity = bad("max_linear_velocity", map_.max_linear_velocity, 1.0);
    }
    if (!(std::isfinite(map_.max_angular_velocity) && map_.max_angular_velocity > 0.0)) {
      map_.max_angular_velocity = bad("max_angular_velocity", map_.max_angular_velocity, 2.0);
    }
    // max_duty fails SAFE: an unusable value must never fall back to full power.
    if (!std::isfinite(map_.max_duty) || map_.max_duty <= 0.0) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Invalid max_duty=%g (must be finite and > 0): using 0.0, the robot will NOT move "
        "until max_duty is fixed", map_.max_duty);
      map_.max_duty = 0.0;
    } else if (map_.max_duty > 1.0) {
      RCLCPP_WARN(this->get_logger(), "max_duty=%g > 1, using 1.0", map_.max_duty);
      map_.max_duty = 1.0;
    }
    for (double * a : {&map_.left_alpha, &map_.right_alpha}) {
      if (!std::isfinite(*a) || *a < 0.0) {
        *a = bad("motor_alpha", *a, 1.0);
      }
    }
    for (double * i : {&map_.intercept_straight, &map_.intercept_spin}) {
      if (!std::isfinite(*i) || *i < 0.0 || *i >= 1.0) {
        *i = bad("duty_intercept_*", *i, 0.0);
      }
    }
    if (map_.max_duty > 0.0) {
      if (map_.intercept_straight > 0.0 && map_.intercept_straight >= map_.max_duty) {
        RCLCPP_WARN(
          this->get_logger(),
          "duty_intercept_straight=%g >= max_duty=%g: driving can never move",
          map_.intercept_straight, map_.max_duty);
      }
      if (map_.intercept_spin > 0.0 && map_.intercept_spin >= map_.max_duty) {
        RCLCPP_WARN(
          this->get_logger(),
          "duty_intercept_spin=%g >= max_duty=%g: spinning in place can never move",
          map_.intercept_spin, map_.max_duty);
      }
    }
    for (double * m : {&map_.min_wheel_speed_straight, &map_.min_wheel_speed_spin}) {
      if (!std::isfinite(*m) || *m < 0.0) {
        *m = bad("min_wheel_speed_*", *m, 0.0);
      }
    }
    for (double * b : {&breakaway_duty_straight_, &breakaway_duty_spin_}) {
      if (!std::isfinite(*b) || *b < 0.0 || *b > 1.0) {
        *b = bad("breakaway_duty_*", *b, 0.0);
      }
    }
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const auto cmd = jetank_motor_control::sanitize_cmd(msg->linear.x, msg->angular.z);
    if (!cmd.valid) {
      // Non-finite command: the next tick stops the motors; the watchdog is
      // NOT refreshed.
      cmd_lin_ = 0.0;
      cmd_ang_ = 0.0;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Non-finite cmd_vel (linear.x=%f, angular.z=%f) rejected, motors stopped",
        msg->linear.x, msg->angular.z);
      return;
    }

    cmd_lin_ = cmd.linear;
    cmd_ang_ = cmd.angular;
    last_cmd_time_ = SteadyClock::now();
    have_cmd_ = true;
  }

  // Applies the breakaway kick to one track and returns the duty to write.
  // A track "starts from rest" when its target sign becomes non-zero and
  // differs from the sign at the previous tick (a sign change counts).
  double applyKick(
    Track & t, double target, jetank_motor_control::DriveMode mode, SteadyTime now,
    bool & kicking_out)
  {
    const int sign = jetank_motor_control::duty_sign(target);
    if (sign == 0 || sign != t.prev_sign) {
      t.kicking = false;
      if (sign != 0 && breakaway_ms_ > 0) {
        const double kick_duty = (mode == jetank_motor_control::DriveMode::kSpin) ?
          breakaway_duty_spin_ : breakaway_duty_straight_;
        if (kick_duty > 0.0 && (!t.has_kicked || now - t.last_kick_start >= kRekickLockout)) {
          t.kicking = true;
          t.has_kicked = true;
          t.last_kick_start = now;
          t.kick_end = now + std::chrono::milliseconds(breakaway_ms_);
        }
      }
    }
    t.prev_sign = sign;
    if (t.kicking && now >= t.kick_end) {
      t.kicking = false;  // the kick ends by time
    }
    kicking_out = t.kicking;
    if (!t.kicking) {
      return target;
    }
    const double kick_duty = (mode == jetank_motor_control::DriveMode::kSpin) ?
      breakaway_duty_spin_ : breakaway_duty_straight_;
    // Capped at max_duty like every other duty: F4 calibrates with a reduced
    // max_duty precisely to bound a runaway.
    const double mag = std::min(map_.max_duty, std::max(kick_duty, std::fabs(target)));
    return sign * mag;
  }

  void writeTrack(const char * name, Motor & motor, Track & t, double duty, SteadyTime now)
  {
    using namespace jetank_motor_control;
    const int sb = duty_sign(duty) * duty_to_byte(duty);
    if (!t.written || sb != t.last_signed_byte || now - t.last_write >= kRefresh) {
      if (motor.setDuty(duty)) {
        t.written = true;
        t.last_signed_byte = sb;
        t.last_write = now;
        t.write_failures = 0;
      } else {
        // Do not record the byte: force a retry on the next 20 ms tick.
        t.written = false;
        if (++t.write_failures > kWriteFailLogThreshold) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "%s track: %d consecutive I2C write failures, motor state unknown",
            name, t.write_failures);
        }
      }
    }
  }

  void controlTick()
  {
    using namespace jetank_motor_control;
    const SteadyTime now = SteadyClock::now();

    if (!motors_ok_) {
      // No usable driver: write nothing, report zeros, hold odometry still.
      odom_yaw_.setStationary(true, steadySeconds());
      cur_lin_vel_ = 0.0;
      cur_ang_vel_ = 0.0;
      last_left_value_ = 0.0;
      last_right_value_ = 0.0;
      const float zeros[4] = {0.f, 0.f, 0.f, 0.f};
      if (++ticks_since_report_ >= kReportEveryTicks) {
        std_msgs::msg::Float32MultiArray m;
        m.data.assign(zeros, zeros + 4);
        applied_duty_publisher_->publish(m);
        ticks_since_report_ = 0;
      }
      return;
    }

    // Watchdog on the steady clock: stop = 1.0 s + at most one tick after the
    // last valid command.
    const bool watchdog = !have_cmd_ || (now - last_cmd_time_) > kWatchdog;
    if (watchdog && have_cmd_ && !watchdog_logged_) {
      RCLCPP_WARN(this->get_logger(), "No cmd_vel received for 1.0 s, motors stopped");
    }
    watchdog_logged_ = watchdog;

    const double lin = watchdog ? 0.0 : cmd_lin_;
    const double ang = watchdog ? 0.0 : cmd_ang_;
    const DutyCommand d = map_twist(lin, ang, map_);

    bool left_kick = false;
    bool right_kick = false;
    const double left_duty = applyKick(left_track_, d.left_duty, d.mode, now, left_kick);
    const double right_duty = applyKick(right_track_, d.right_duty, d.mode, now, right_kick);

    writeTrack("left", *left_motor_, left_track_, left_duty, now);
    writeTrack("right", *right_motor_, right_track_, right_duty, now);

    last_left_value_ = left_duty;
    last_right_value_ = right_duty;
    // "Stationary" is the applied duty (cur_*_vel_ reads zero during a kick or
    // a floored track although the motors are driven).
    odom_yaw_.setStationary(left_duty == 0.0 && right_duty == 0.0, steadySeconds());

    // Open-loop odometry integrates the desaturated command twist; a track
    // below its floor or in a kick contributes zero.
    const bool left_zero = d.left_floored || left_kick;
    const bool right_zero = d.right_floored || right_kick;
    if (!left_zero && !right_zero) {
      cur_lin_vel_ = d.linear;
      cur_ang_vel_ = d.angular;
    } else {
      twist_from_wheels(
        left_zero ? 0.0 : d.left_speed, right_zero ? 0.0 : d.right_speed,
        map_.track_width, cur_lin_vel_, cur_ang_vel_);
    }

    // Applied-duty report (layout documented in duty_map.hpp).
    const float report[4] = {
      static_cast<float>(left_duty), static_cast<float>(right_duty),
      static_cast<float>(d.mode == DriveMode::kSpin ? 1 : 0),
      static_cast<float>((left_kick || right_kick) ? 1 : 0)};
    bool changed = false;
    for (int k = 0; k < 4; ++k) {
      changed = changed || report[k] != last_report_[k];
    }
    if (changed || ++ticks_since_report_ >= kReportEveryTicks) {
      std_msgs::msg::Float32MultiArray m;
      m.data.assign(report, report + 4);
      applied_duty_publisher_->publish(m);
      std::copy(report, report + 4, last_report_);
      ticks_since_report_ = 0;
    }
  }

  // Samples the INA219 on the last kBatterySamples ticks of every 50-tick
  // cycle and publishes the median. A read error or an implausible value is
  // published as unknown (NaN, present=false), never as a low battery.
  void batteryTick()
  {
    ++battery_ticks_;
    if (battery_ticks_ <= kBatteryCycleTicks - kBatterySamples) {
      return;
    }
    const double v = ina_.readBusVolts();
    battery_samples_.push_back(jetank_motor_control::plausible_pack_volts(v));
    shunt_samples_.push_back(ina_.readShuntMv());
    if (battery_ticks_ < kBatteryCycleTicks) {
      return;
    }
    battery_ticks_ = 0;
    const double volts = jetank_motor_control::median_finite(battery_samples_);
    battery_samples_.clear();
    const double shunt_mv = jetank_motor_control::median_finite(shunt_samples_);
    shunt_samples_.clear();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    using jetank_motor_control::ChargeState;
    ChargeState charge = ChargeState::kUnknown;
    double current = nan;
    if (std::isfinite(volts)) {
      // Raw sign: as measured. Once ina219_charge_sign is set (+-1), positive
      // = charging, like sensor_msgs/BatteryState.
      const double raw = jetank_motor_control::ina219_current_a(shunt_mv, ina219_shunt_ohms_);
      current = (charge_sign_ != 0) ? charge_sign_ * raw : raw;
      charge = jetank_motor_control::classify_charge(raw, charge_sign_, charge_threshold_a_);
    }
    charge = charge_debounce_.update(charge);
    sensor_msgs::msg::BatteryState m;
    m.header.stamp = this->get_clock()->now();
    m.voltage = static_cast<float>(volts);
    m.current = static_cast<float>(current);
    m.charge = static_cast<float>(nan);
    m.capacity = static_cast<float>(nan);
    m.design_capacity = static_cast<float>(nan);
    m.percentage = static_cast<float>(nan);
    m.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
    if (std::isfinite(volts) && charge == ChargeState::kCharging) {
      m.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
    } else if (std::isfinite(volts) && charge == ChargeState::kDischarging) {
      m.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
    }
    m.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
    m.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
    m.present = std::isfinite(volts);
    battery_publisher_->publish(m);
    if (!m.present) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 30000,
        "INA219 battery read failed or implausible (not 6-13.5 V): publishing unknown");
    }
  }

  void publishOdometry()
  {
    const rclcpp::Time now = this->get_clock()->now();
    // dt on the steady clock (immune to wall-clock / sim-time jumps); the stamps
    // below still use the node clock.
    const SteadyTime steady_now = SteadyClock::now();
    double dt = std::chrono::duration<double>(steady_now - last_odom_steady_).count();
    last_odom_steady_ = steady_now;
    if (!(dt > 0.0) || dt > 1.0) {
      dt = 0.0;  // skip integration on stalls / first tick
    }

    // Yaw rate: gyro when calibrated and fresh, else the commanded one. Linear
    // velocity stays commanded, scaled by the measured real/commanded ratio.
    const double lin = cur_lin_vel_ * odom_linear_scale_;
    jetank_motor_control::YawRate yr{cur_ang_vel_, false};
    if (use_imu_yaw_) {
      yr = odom_yaw_.takeYawRate(yr.rate, steadySeconds());
    }
    imuDiagnostics(yr.from_imu);

    // Integrate the body velocity with the midpoint heading
    // (theta + w*dt/2): second-order accurate on arcs, not exact (the chord of
    // the arc is slightly shorter than v*dt).
    const double theta_mid = theta_ + 0.5 * yr.rate * dt;
    x_ += lin * std::cos(theta_mid) * dt;
    y_ += lin * std::sin(theta_mid) * dt;
    theta_ += yr.rate * dt;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, theta_);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = lin;
    odom.twist.twist.angular.z = yr.rate;
    // Loose covariance — this is dead-reckoning without encoders.
    odom.pose.covariance[0] = 0.05;
    odom.pose.covariance[7] = 0.05;
    odom.pose.covariance[35] = 0.1;
    odom.twist.covariance[0] = 0.05;
    odom.twist.covariance[35] = 0.1;
    odom_publisher_->publish(odom);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now;
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    const double t = steadySeconds();
    const auto & w = msg->angular_velocity;
    const auto & a = msg->linear_acceleration;
    if (!std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z) ||
      !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z))
    {
      return;  // counted as no sample, so the "no IMU samples" warning still fires
    }
    if (imu_samples_++ == 0) {
      imu_first_sample_ = t;
    }
    odom_yaw_.addSample({w.x, w.y, w.z}, {a.x, a.y, a.z}, t);
  }

  // Throttled log lines about the IMU yaw source; called from publishOdometry.
  void imuDiagnostics(bool from_imu)
  {
    if (!use_imu_yaw_) {
      return;
    }
    const double t = steadySeconds();

    // Yaw-source change: at most one line per 5 s (a suppressed change is
    // logged later if it still differs).
    if (from_imu != yaw_from_imu_ && t - last_source_log_ >= 5.0) {
      yaw_from_imu_ = from_imu;
      last_source_log_ = t;
      if (from_imu) {
        RCLCPP_INFO(this->get_logger(), "Odometry yaw source: IMU gyro");
      } else {
        RCLCPP_WARN(
          this->get_logger(),
          "Odometry yaw source: commanded yaw rate (IMU missing, stale or not calibrated)");
      }
    }

    if (imu_samples_ == 0) {
      if (!imu_missing_logged_ && t - imu_start_ >= 5.0) {
        imu_missing_logged_ = true;
        RCLCPP_WARN(
          this->get_logger(), "No IMU sample on '%s' 5 s after start: odometry yaw is commanded",
          imu_topic_.c_str());
      }
      return;
    }

    if (!odom_yaw_.calibrated()) {
      if (t - imu_first_sample_ >= 10.0) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 30000,
          "IMU samples arrive but the gyro is not calibrated (needs the robot still, accel "
          "8.5-11 m/s^2); last window max gyro std %.4f rad/s",
          odom_yaw_.lastWindowMaxStd());
      }
      return;
    }

    const auto b = odom_yaw_.bias();
    const auto u = odom_yaw_.up();
    const int recals = odom_yaw_.recalibrations();
    if (!imu_calib_logged_ || recals != logged_recals_) {
      RCLCPP_INFO(
        this->get_logger(),
        "IMU %s: bias (%.3f, %.3f, %.3f) rad/s, up (%.3f, %.3f, %.3f), recalibrations=%d",
        imu_calib_logged_ ? "recalibrated (swap)" : "calibrated", b.x, b.y, b.z, u.x, u.y, u.z,
        recals);
      imu_calib_logged_ = true;
      logged_recals_ = recals;
      logged_bias_ = b;
      last_bias_log_ = t;
    } else if (t - last_bias_log_ >= 60.0) {
      const double moved = std::sqrt(
        (b.x - logged_bias_.x) * (b.x - logged_bias_.x) +
        (b.y - logged_bias_.y) * (b.y - logged_bias_.y) +
        (b.z - logged_bias_.z) * (b.z - logged_bias_.z));
      if (moved > 0.005) {
        RCLCPP_INFO(
          this->get_logger(),
          "IMU gyro bias moved by %.4f rad/s: now (%.3f, %.3f, %.3f), recalibrations=%d",
          moved, b.x, b.y, b.z, recals);
        logged_bias_ = b;
        last_bias_log_ = t;
      }
    }
  }

  void publishStatus()
  {
    auto message = std_msgs::msg::String();
    std::ostringstream ss;
    ss << "Robot Status. Left=" << last_left_value_
       << " Right=" << last_right_value_
       << " Standby: Active";
    message.data = ss.str();
    status_publisher_->publish(message);
  }

  // Immediate stop outside the tick (start-up, shutdown): full-off on both
  // tracks and reset of the per-track state.
  void stop()
  {
    const bool left_ok = left_motor_->stop();
    const bool right_ok = right_motor_->stop();
    if ((!left_ok || !right_ok) && motors_ok_) {
      RCLCPP_ERROR(
        this->get_logger(), "Stop: I2C write failed (left=%d right=%d); outputs may still be on",
        left_ok ? 1 : 0, right_ok ? 1 : 0);
    }
    last_left_value_ = 0.0;
    last_right_value_ = 0.0;
    left_track_ = Track{};
    right_track_ = Track{};
    left_track_.written = right_track_.written = true;
    // Zero the integrated velocity so odometry holds still while stopped.
    cur_lin_vel_ = 0.0;
    cur_ang_vel_ = 0.0;
  }

  std::unique_ptr<Motor> left_motor_;
  std::unique_ptr<Motor> right_motor_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr applied_duty_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr odom_timer_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_publisher_;
  rclcpp::TimerBase::SharedPtr battery_timer_;

  jetank_motor_control::DutyMapParams map_;
  double breakaway_duty_straight_ = 0.0;
  double breakaway_duty_spin_ = 0.0;
  int64_t breakaway_ms_ = 0;
  bool motors_ok_ = false;

  // Latest command (written by the callback, read by the tick).
  double cmd_lin_ = 0.0, cmd_ang_ = 0.0;
  bool have_cmd_ = false;
  SteadyTime last_cmd_time_{};
  bool watchdog_logged_ = false;

  Track left_track_, right_track_;
  float last_report_[4] = {0.f, 0.f, 0.f, 0.f};
  int ticks_since_report_ = 0;

  double last_left_value_ = 0.0;
  double last_right_value_ = 0.0;

  // Battery readout state.
  jetank_motor_control::Ina219 ina_;
  int battery_ticks_ = 0;
  std::vector<double> battery_samples_;
  std::vector<double> shunt_samples_;
  jetank_motor_control::ChargeDebounce charge_debounce_;
  double ina219_shunt_ohms_ = 0.1;
  int charge_sign_ = 0;
  double charge_threshold_a_ = 0.05;

  // Open-loop odometry state.
  bool publish_odom_ = true;
  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_footprint";
  double x_ = 0.0, y_ = 0.0, theta_ = 0.0;
  double cur_lin_vel_ = 0.0, cur_ang_vel_ = 0.0;
  double odom_linear_scale_ = 1.0;
  SteadyTime last_odom_steady_{};

  // IMU yaw state.
  bool use_imu_yaw_ = true;
  std::string imu_topic_ = "/imu/data_raw";
  jetank_motor_control::OdomYaw odom_yaw_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  uint64_t imu_samples_ = 0;
  double imu_start_ = 0.0;
  double imu_first_sample_ = 0.0;
  bool imu_missing_logged_ = false;
  bool yaw_from_imu_ = false;
  double last_source_log_ = -1e9;
  bool imu_calib_logged_ = false;
  int logged_recals_ = 0;
  jetank_motor_control::Vec3 logged_bias_{0.0, 0.0, 0.0};
  double last_bias_log_ = 0.0;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<RobotController>();

    // Capture only the logger: capturing the node shared_ptr keeps it alive
    // past main() so its destructor (and stop()) never ran.
    auto logger = node->get_logger();
    rclcpp::on_shutdown(
      [logger]() {
        RCLCPP_INFO(logger, "Shutting down JetTank robot controller...");
      });

    rclcpp::spin(node);

    // Context is shut down but the node (and its open I2C) is still alive.
    node->stopOutputs();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("robot_controller"), "Exception: %s", e.what());
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
