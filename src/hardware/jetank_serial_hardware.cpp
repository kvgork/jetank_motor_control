#include "jetank_motor_control/jetank_serial_hardware.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
constexpr const char * kLogger = "JetankSerialHardware";

// Telemetry thresholds (F3.6).
constexpr double kVoltageWarnBelowV = 6.0;
constexpr double kTemperatureWarnAboveC = 60.0;

std::string fmt(const char * f, double v)
{
  char buf[48];
  std::snprintf(buf, sizeof(buf), f, v);
  return std::string(buf);
}
}  // namespace

namespace jetank_motor_control
{

hardware_interface::CallbackReturn JetankSerialHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Connection parameters (declared in the <hardware> block of the xacro).
  auto it = info_.hardware_parameters.find("serial_port");
  if (it != info_.hardware_parameters.end()) {
    serial_port_ = it->second;
  }
  it = info_.hardware_parameters.find("baud_rate");
  if (it != info_.hardware_parameters.end()) {
    try {
      baud_rate_ = std::stoi(it->second);
    } catch (const std::exception &) {
      RCLCPP_WARN(
        rclcpp::get_logger(kLogger), "Invalid baud_rate '%s'; using %d",
        it->second.c_str(), baud_rate_);
    }
  }
  // Reply-wait policy for WRITE instructions. Conservative default (true)
  // preserves the original behavior: wait for/consume the status packet after
  // each write. Only set false once the servos' status-return level is
  // configured for no-reply on writes (HW tuning flag).
  it = info_.hardware_parameters.find("expect_write_replies");
  if (it != info_.hardware_parameters.end()) {
    const std::string & v = it->second;
    if (v == "false" || v == "False" || v == "FALSE" || v == "0") {
      expect_write_replies_ = false;
    } else if (v == "true" || v == "True" || v == "TRUE" || v == "1") {
      expect_write_replies_ = true;
    } else {
      RCLCPP_WARN(
        rclcpp::get_logger(kLogger),
        "Invalid expect_write_replies '%s'; using %s", v.c_str(),
        expect_write_replies_ ? "true" : "false");
    }
  }
  bus_.set_expect_write_replies(expect_write_replies_);

  // Fault / diagnostics reporting node. Owned by the plugin and NOT spun (a
  // publisher needs no executor). No global arguments and no parameter
  // services, so it cannot pick up the controller_manager's --ros-args or
  // add parameter servers to the RT process. Absolute topic names.
  try {
    diag_node_ = std::make_shared<rclcpp::Node>(
      "jetank_serial_hardware_diag",
      rclcpp::NodeOptions().use_global_arguments(false).start_parameter_services(false));
    fault_pub_ = diag_node_->create_publisher<std_msgs::msg::Bool>(
      "/servo_bus/fault", rclcpp::QoS(1).reliable().transient_local());
    diag_pub_ = diag_node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Failed to create the diagnostics node: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Allocate generic storage for every declared interface and identify the
  // joints backed by a real servo (those carrying a `servo_id` param).
  for (const auto & joint : info_.joints) {
    for (const auto & ci : joint.command_interfaces) {
      commands_[joint.name][ci.name] = std::numeric_limits<double>::quiet_NaN();
    }
    for (const auto & si : joint.state_interfaces) {
      states_[joint.name][si.name] = 0.0;
    }

    const auto sid = joint.parameters.find("servo_id");
    if (sid == joint.parameters.end()) {
      continue;  // virtual joint (gripper_right / wheels) — mirror in read()
    }

    ServoJoint sj;
    sj.name = joint.name;
    try {
      sj.id = static_cast<uint8_t>(std::stoi(sid->second));
    } catch (const std::exception &) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger), "Joint '%s' has invalid servo_id '%s'",
        joint.name.c_str(), sid->second.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Optional per-joint calibration params (defaults are sensible for an
    // uncalibrated SMS/STS servo; real values come from the bench calibration).
    auto get_param = [&joint](const std::string & key, double fallback) {
      const auto p = joint.parameters.find(key);
      if (p == joint.parameters.end()) {
        return fallback;
      }
      try {
        return std::stod(p->second);
      } catch (const std::exception &) {
        return fallback;
      }
    };
    sj.offset_ticks = get_param("offset", sj.offset_ticks);
    sj.direction = get_param("direction", sj.direction);
    sj.ticks_per_rad = get_param("ticks_per_rad", sj.ticks_per_rad);
    // Goal speed limit (0 / absent = full speed). Gripper only today: a full-speed
    // stroke of servo 4 collapsed the whole servo rail (2026-12-23).
    sj.goal_speed = static_cast<uint16_t>(
      std::clamp(std::lround(get_param("goal_speed", 0.0)), 0L, 1000L));

    // F3.3 tracking stall relief (0 / absent = off) and its trigger; F3.6 arm
    // stall watch (flag only). These params are read ONLY here.
    StallParams sp;
    sp.relief_ticks = std::max(
      0,
      static_cast<int>(std::lround(get_param("stall_relief_ticks", 0.0))));
    sp.error_ticks = std::max(
      1,
      static_cast<int>(std::lround(get_param("stall_error_ticks", 3.0))));
    sp.no_motion_s = get_param("stall_time_s", 0.5);
    const int watch_ticks =
      std::max(0, static_cast<int>(std::lround(get_param("stall_watch_ticks", 0.0))));
    if (sp.relief_ticks > 0) {
      sj.stall.configure(sp);
    } else if (watch_ticks > 0) {
      StallParams wp;
      wp.relief_ticks = 0;
      wp.error_ticks = watch_ticks + 1;  // "goal error > watch_ticks"
      wp.no_motion_s = get_param("stall_watch_time_s", 2.0);
      sj.stall.configure(wp);
      sj.stall_watch_only = true;
    }

    servo_joints_.push_back(sj);
  }

  health_.configure(servo_joints_.size());
  if (!servo_joints_.empty()) {
    telem_period_s_ = 1.0 / static_cast<double>(servo_joints_.size());
  }

  // Resolve hot-loop pointers once: std::map nodes have stable addresses and
  // no further inserts happen after this point, so read()/write() can use
  // direct pointers instead of string-keyed lookups every 50 Hz cycle.
  for (auto & sj : servo_joints_) {
    const auto js = states_.find(sj.name);
    if (js != states_.end()) {
      const auto p = js->second.find("position");
      sj.state_position = (p != js->second.end()) ? &p->second : nullptr;
      const auto v = js->second.find("velocity");
      sj.state_velocity = (v != js->second.end()) ? &v->second : nullptr;
    }
    const auto jc = commands_.find(sj.name);
    if (jc != commands_.end()) {
      const auto c = jc->second.find("position");
      sj.cmd_position = (c != jc->second.end()) ? &c->second : nullptr;
    }
  }

  // Precompute the virtual-joint mirror pairs (state <- command) so read()
  // does not rescan joint names each cycle.
  for (auto & joint : states_) {
    const bool is_servo = std::any_of(
      servo_joints_.begin(), servo_joints_.end(),
      [&joint](const ServoJoint & s) {return s.name == joint.first;});
    if (is_servo) {
      continue;
    }
    const auto cmd_it = commands_.find(joint.first);
    if (cmd_it == commands_.end()) {
      continue;
    }
    for (auto & iface : joint.second) {
      const auto c = cmd_it->second.find(iface.first);
      if (c != cmd_it->second.end()) {
        mirror_pairs_.emplace_back(&iface.second, &c->second);
      }
    }
  }

  RCLCPP_INFO(
    rclcpp::get_logger(kLogger),
    "Initialized: %zu joints (%zu real servos) on %s @ %d baud "
    "(expect_write_replies=%s)",
    info_.joints.size(), servo_joints_.size(), serial_port_.c_str(), baud_rate_,
    expect_write_replies_ ? "true" : "false");

  return hardware_interface::CallbackReturn::SUCCESS;
}

double JetankSerialHardware::rad_to_ticks(const ServoJoint & j, double rad) const
{
  return j.offset_ticks + j.direction * rad * j.ticks_per_rad;
}

double JetankSerialHardware::ticks_to_rad(const ServoJoint & j, double ticks) const
{
  return (ticks - j.offset_ticks) / (j.direction * j.ticks_per_rad);
}

double JetankSerialHardware::steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
         .count();
}

bool JetankSerialHardware::commanded_ticks(const ServoJoint & j, int & ticks) const
{
  if (j.cmd_position == nullptr || !std::isfinite(*j.cmd_position)) {
    return false;
  }
  const double t = std::clamp(
    rad_to_ticks(j, *j.cmd_position), 0.0, static_cast<double>(FeetechBus::POSITION_MAX));
  ticks = static_cast<int>(std::lround(t));
  return true;
}

void JetankSerialHardware::shutdown_bus()
{
  if (bus_.is_open()) {
    for (const auto & sj : servo_joints_) {
      bus_.set_torque(sj.id, false);  // best effort
    }
    bus_.close();
  }
}

void JetankSerialHardware::publish_fault(bool fault)
{
  try {
    if (fault_pub_) {
      std_msgs::msg::Bool msg;
      msg.data = fault;
      fault_pub_->publish(msg);
    }
  } catch (...) {
    // never let a publish failure escape into the controller_manager loop
  }
}

void JetankSerialHardware::publish_diagnostics(double now, bool fault)
{
  try {
    publish_diagnostics_impl(now, fault);
  } catch (...) {
    // diagnostics are best effort; nothing may escape read()/on_error
  }
}

void JetankSerialHardware::publish_diagnostics_impl(double now, bool fault)
{
  if (!diag_pub_ || !diag_node_) {
    return;
  }
  using diagnostic_msgs::msg::DiagnosticStatus;
  using diagnostic_msgs::msg::KeyValue;

  DiagnosticStatus st;
  st.name = "jetank_servo_bus";
  st.hardware_id = serial_port_;
  uint8_t level = DiagnosticStatus::OK;
  std::string message = "OK";
  auto raise = [&](uint8_t lvl, const std::string & why) {
    if (lvl > level) {
      level = lvl;
      message = why;
    }
  };
  auto kv = [&st](const std::string & k, const std::string & v) {
    KeyValue e;
    e.key = k;
    e.value = v;
    st.values.push_back(e);
  };

  kv("fault", fault ? "true" : "false");
  for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
    const auto & sj = servo_joints_[i];
    const std::string pre = "servo" + std::to_string(sj.id) + ".";
    const double age = health_.age(i, now);
    kv(pre + "joint", sj.name);
    if (sj.telem_valid) {
      const double volts = sj.telem.voltage_raw * 0.1;
      kv(pre + "load_pct", fmt("%.1f", decode_servo_load_percent(sj.telem.load_raw)));
      kv(pre + "voltage_v", fmt("%.1f", volts));
      kv(pre + "temperature_c", std::to_string(sj.telem.temperature_c));
      if (volts < kVoltageWarnBelowV) {
        raise(DiagnosticStatus::WARN, "servo " + std::to_string(sj.id) + " voltage low");
      }
      if (sj.telem.temperature_c > kTemperatureWarnAboveC) {
        raise(DiagnosticStatus::WARN, "servo " + std::to_string(sj.id) + " hot");
      }
    } else {
      kv(pre + "load_pct", "n/a");
      kv(pre + "voltage_v", "n/a");
      kv(pre + "temperature_c", "n/a");
    }
    kv(pre + "miss_streak", std::to_string(health_.miss_streak(i)));
    kv(pre + "last_seen_age_s", fmt("%.3f", age));
    kv(pre + "last_err", std::to_string(health_.last_err(i)));
    const bool stalled = sj.stall.stalled();
    kv(pre + "stalled", stalled ? "true" : "false");
    if (stalled && sj.stall_watch_only) {
      raise(DiagnosticStatus::WARN, "servo " + std::to_string(sj.id) + " stalled");
    }
  }
  if (fault) {
    raise(DiagnosticStatus::ERROR, "servo bus fault");
  }
  st.level = level;
  st.message = message;

  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = diag_node_->now();
  arr.status.push_back(st);
  diag_pub_->publish(arr);
}

hardware_interface::CallbackReturn JetankSerialHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (fault_latched_) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger),
      "servo bus faulted in this process — restart the launch");
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn JetankSerialHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  if (fault_latched_) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger),
      "servo bus faulted in this process — restart the launch");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!bus_.open(serial_port_, baud_rate_)) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Failed to open serial port %s",
      serial_port_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Order: ping + read present (ALL servos) -> write goal = present -> torque
  // on. Reading everything first means a dead servo aborts activation before
  // any torque is enabled. A failed initial read is an activation failure.
  std::vector<uint16_t> present(servo_joints_.size(), 0);
  for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
    auto & sj = servo_joints_[i];
    if (!bus_.ping(sj.id)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger), "Servo id %u (%s) did not respond to ping",
        sj.id, sj.name.c_str());
      shutdown_bus();
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (!bus_.read_present_position(sj.id, present[i])) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger),
        "Servo id %u (%s): initial present-position read failed; refusing to enable torque",
        sj.id, sj.name.c_str());
      shutdown_bus();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
    auto & sj = servo_joints_[i];
    // Goal = present so the first torque-on cannot move the arm.
    if (!bus_.write_goal_position(sj.id, present[i])) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger), "Servo id %u (%s): goal write failed (TX)", sj.id,
        sj.name.c_str());
      shutdown_bus();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (auto & sj : servo_joints_) {
    if (sj.goal_speed > 0 && !bus_.set_goal_speed(sj.id, sj.goal_speed)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger),
        "Servo id %u (%s): goal speed %u write/read-back failed; aborting activation",
        sj.id, sj.name.c_str(), sj.goal_speed);
      shutdown_bus();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (auto & sj : servo_joints_) {
    if (!bus_.set_torque(sj.id, true)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger), "Servo id %u (%s): torque-on failed (TX)", sj.id,
        sj.name.c_str());
      shutdown_bus();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Read back torque-enable (reg 40) of every servo: a torque-on write whose
  // reply is optional must not leave the arm limp while we report ACTIVE.
  for (auto & sj : servo_joints_) {
    bool enabled = false;
    if (!bus_.read_torque_enable(sj.id, enabled) || !enabled) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger),
        "Servo id %u (%s): torque read-back after torque-on %s; aborting activation", sj.id,
        sj.name.c_str(), enabled ? "failed" : "shows torque OFF");
      shutdown_bus();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
    auto & sj = servo_joints_[i];
    const double rad = ticks_to_rad(sj, static_cast<double>(present[i]));
    if (sj.state_position != nullptr) {
      *sj.state_position = rad;
    }
    if (sj.cmd_position != nullptr) {
      *sj.cmd_position = rad;
    }
    sj.prev_position = rad;
    sj.prev_ticks = present[i];
    sj.present_ticks = present[i];
    sj.present_valid = true;
    sj.prev_valid = true;
    sj.telem_valid = false;
    sj.stall.reset();
  }

  const double now = steady_now();
  health_.start(now);
  telem_next_ = 0;
  telem_last_ = now;
  diag_last_ = now;
  last_verdict_ = HealthVerdict{};
  active_ = true;
  publish_fault(false);

  RCLCPP_INFO(rclcpp::get_logger(kLogger), "Activated — torque enabled on all servos");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn JetankSerialHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  shutdown_bus();
  RCLCPP_INFO(rclcpp::get_logger(kLogger), "Deactivated — torque disabled, port closed");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn JetankSerialHardware::on_error(
  const rclcpp_lifecycle::State & previous_state)
{
  try {
    const bool from_active =
      previous_state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE || active_;
    const double now = steady_now();
    active_ = false;
    if (from_active) {
      // Process-lifetime latch: recovery requires a restart of the launch.
      fault_latched_ = true;
    }

    // Latch the fault first: the bus work below can take tens of ms on a silent bus.
    if (from_active) {
      publish_fault(true);
    }
    for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLogger),
        "on_error: servo %u (%s) last seen %.2f s ago, miss streak %u",
        servo_joints_[i].id, servo_joints_[i].name.c_str(), health_.age(i, now),
        health_.miss_streak(i));
    }
    shutdown_bus();
    if (from_active) {
      publish_diagnostics(now, true);
    }
    RCLCPP_ERROR(
      rclcpp::get_logger(kLogger), "Hardware error%s — torque-off attempted, port closed",
      from_active ? " while ACTIVE (fault published, latched until process restart)" : "");
  } catch (...) {
    active_ = false;
    fault_latched_ = true;
    try {
      shutdown_bus();
    } catch (...) {
    }
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
JetankSerialHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (auto & joint : states_) {
    for (auto & iface : joint.second) {
      interfaces.emplace_back(joint.first, iface.first, &iface.second);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
JetankSerialHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (auto & joint : commands_) {
    for (auto & iface : joint.second) {
      interfaces.emplace_back(joint.first, iface.first, &iface.second);
    }
  }
  return interfaces;
}

hardware_interface::return_type JetankSerialHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  try {
    return read_impl();
  } catch (...) {
    // Nothing may escape into the controller_manager loop: report ERROR so the
    // normal on_error path (torque-off, fault latch) runs.
    return hardware_interface::return_type::ERROR;
  }
}

hardware_interface::return_type JetankSerialHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  try {
    return write_impl();
  } catch (...) {
    return hardware_interface::return_type::ERROR;
  }
}

hardware_interface::return_type JetankSerialHardware::read_impl()
{
  if (active_ && bus_.is_open()) {
    const double now = steady_now();
    bool any_miss = false;

    // Real servos: read present position. Velocity = delta position over the
    // STEADY-clock time since the last good read (not the nominal period: a
    // stretched cycle must not fake a velocity), 0 for |delta tick| <= 1.
    for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
      auto & sj = servo_joints_[i];
      uint16_t ticks = 0;
      uint8_t err = 0;
      bool ok = bus_.read_present_position(sj.id, ticks, &err);
      if (ok) {
        health_.note_err(i, err);
        if (health_.torque_check_pending(i)) {
          // After ANY miss: read torque enable before this servo gets a goal
          // write again. Never re-enable torque from here.
          bool enabled = false;
          uint8_t terr = 0;
          if (bus_.read_torque_enable(sj.id, enabled, &terr)) {
            health_.note_err(i, terr);
            health_.on_torque_state(i, enabled);
            if (!enabled) {
              RCLCPP_ERROR(
                rclcpp::get_logger(kLogger),
                "Servo %u (%s) answered after a miss but torque is OFF (servo reset?)", sj.id,
                sj.name.c_str());
              continue;  // verdict below returns ERROR
            }
          } else {
            ok = false;
          }
        }
      }
      if (!ok) {
        // Hold the last good position, zero the velocity (the old "hold the
        // last non-zero velocity" masked a dead bus), skip this servo's write.
        health_.on_read_miss(i);
        sj.stall.on_miss();
        if (sj.state_velocity != nullptr) {
          *sj.state_velocity = 0.0;
        }
        any_miss = true;
        continue;
      }

      const double dt = health_.on_read_ok(i, now, err);
      const double rad = ticks_to_rad(sj, static_cast<double>(ticks));
      if (sj.state_position != nullptr) {
        *sj.state_position = rad;
      }
      if (sj.state_velocity != nullptr) {
        const bool moved = std::abs(static_cast<int>(ticks) - sj.prev_ticks) > 1;
        *sj.state_velocity =
          (sj.prev_valid && moved && dt > 1e-6) ? (rad - sj.prev_position) / dt : 0.0;
      }
      sj.prev_position = rad;
      sj.prev_ticks = ticks;
      sj.prev_valid = true;
      sj.present_ticks = ticks;
      sj.present_valid = true;

      int goal = 0;
      if (commanded_ticks(sj, goal)) {
        sj.stall.on_sample(static_cast<int>(ticks), goal, now);
      } else {
        sj.stall.reset();
      }
    }

    // Telemetry: at most ONE 4-byte read per cycle, one servo per slot, so
    // each servo is sampled once per second. Skipped while any servo missed
    // this cycle (no extra bus time on a sick bus). Not part of loss detection.
    if (!any_miss && !servo_joints_.empty() && now - telem_last_ >= telem_period_s_) {
      telem_last_ = now;
      auto & sj = servo_joints_[telem_next_];
      uint8_t err = 0;
      FeetechBus::Telemetry t;
      if (bus_.read_telemetry(sj.id, t, &err)) {
        sj.telem = t;
        sj.telem_valid = true;
        health_.note_err(telem_next_, err);
      } else {
        sj.telem_valid = false;
      }
      // Torque watch (once per servo per second): reg 40 == 0 is a servo reset
      // even without a preceding miss. A failed read here is not a loss signal.
      bool torque_on = true;
      uint8_t terr = 0;
      if (bus_.read_torque_enable(sj.id, torque_on, &terr)) {
        health_.note_err(telem_next_, terr);
        if (!torque_on) {
          health_.on_torque_state(telem_next_, false);
          RCLCPP_ERROR(
            rclcpp::get_logger(kLogger), "Servo %u (%s): torque register reads 0 (servo reset?)",
            sj.id, sj.name.c_str());
        }
      }
      telem_next_ = (telem_next_ + 1) % servo_joints_.size();
    }

    const HealthVerdict verdict = health_.evaluate(now);
    for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
      if (health_.warn_due(i, now)) {
        RCLCPP_WARN(
          rclcpp::get_logger(kLogger), "Servo %u (%s) silent for %.2f s (miss streak %u)",
          servo_joints_[i].id, servo_joints_[i].name.c_str(), health_.age(i, now),
          health_.miss_streak(i));
      }
    }
    if (verdict.fault != HealthFault::NONE) {
      last_verdict_ = verdict;
      const auto & sj = servo_joints_[static_cast<std::size_t>(verdict.servo)];
      if (verdict.fault == HealthFault::TORQUE_LOST) {
        RCLCPP_ERROR(
          rclcpp::get_logger(kLogger), "Fault: servo %u (%s) lost torque", sj.id,
          sj.name.c_str());
      } else {
        RCLCPP_ERROR(
          rclcpp::get_logger(kLogger), "Fault: servo %u (%s) silent for %.2f s (> 1.0 s)", sj.id,
          sj.name.c_str(), verdict.silent_s);
      }
      return hardware_interface::return_type::ERROR;
    }

    if (now - diag_last_ >= 1.0) {
      diag_last_ = now;
      publish_diagnostics(now, false);
    }
  }

  // Virtual joints (gripper_right, wheels): mirror command -> state so any
  // claiming controller sees the joint "following" perfectly.
  for (const auto & pair : mirror_pairs_) {
    if (std::isfinite(*pair.second)) {
      *pair.first = *pair.second;
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type JetankSerialHardware::write_impl()
{
  if (!active_ || !bus_.is_open()) {
    return hardware_interface::return_type::OK;
  }
  for (std::size_t i = 0; i < servo_joints_.size(); ++i) {
    const auto & sj = servo_joints_[i];
    int goal = 0;
    if (!commanded_ticks(sj, goal)) {
      continue;  // no valid position command yet
    }
    // After a miss no goal goes out until the torque check has passed (a goal
    // write may re-enable torque on a Feetech servo).
    if (!health_.write_allowed(i) || !sj.present_valid) {
      continue;
    }
    // Stall relief: while stalled write present -/+ relief toward the
    // commanded side, every cycle; otherwise the commanded goal.
    const int to_write = std::clamp(
      sj.stall.goal_to_write(sj.present_ticks, goal), 0,
      static_cast<int>(FeetechBus::POSITION_MAX));
    uint8_t err = 0;
    bool replied = false;
    const bool tx_ok =
      bus_.write_goal_position(sj.id, static_cast<uint16_t>(to_write), &err, &replied);
    health_.on_write(i, tx_ok, replied);
    if (replied) {
      health_.note_err(i, err);
    }
  }
  return hardware_interface::return_type::OK;
}

}  // namespace jetank_motor_control

PLUGINLIB_EXPORT_CLASS(
  jetank_motor_control::JetankSerialHardware, hardware_interface::SystemInterface)
