#ifndef JETANK_MOTOR_CONTROL__JETANK_SERIAL_HARDWARE_HPP_
#define JETANK_MOTOR_CONTROL__JETANK_SERIAL_HARDWARE_HPP_

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/bool.hpp"

#include "jetank_motor_control/feetech_bus.hpp"
#include "jetank_motor_control/servo_health.hpp"
#include "jetank_motor_control/stall_relief.hpp"

namespace jetank_motor_control
{

/// ros2_control SystemInterface for the JeTank's Feetech serial bus servos.
///
/// The same `<ros2_control>` block is shared between sim and hardware (only the
/// `<plugin>` differs), so this interface must export interfaces for ALL joints
/// in the block — arm servos, the gripper, gripper_right (sim mimic), and the
/// four wheels. Joints carrying a `servo_id` param drive a real servo over the
/// Feetech bus; joints without one (gripper_right, wheels — the wheels are driven
/// on hardware by the separate robot_controller node) are "virtual": their state
/// simply mirrors the last command so claiming controllers stay satisfied.
class JetankSerialHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(JetankSerialHardware)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  /// Refuses (ERROR) once a fault latched in this process: recovery requires a
  /// process restart (launch relaunch), never an in-process reconfigure.
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  /// Fault path: publishes /servo_bus/fault=true when entered from ACTIVE,
  /// tries torque-off on every servo, closes the port, returns SUCCESS.
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  hardware_interface::return_type read_impl();
  hardware_interface::return_type write_impl();

  /// A joint backed by a physical Feetech servo.
  struct ServoJoint
  {
    std::string name;
    uint8_t id = 0;
    double offset_ticks = FeetechBus::CENTER_TICKS;  // tick at 0 rad (SCS15: 512)
    double direction = 1.0;                           // +1 or -1
    uint16_t goal_speed = 0;                          // regs 46-47 at activate; 0 = full speed
    // SCS15: 1024 counts over ~300 deg -> counts per radian.
    double ticks_per_rad =
      FeetechBus::POSITION_FULLSCALE /
      (FeetechBus::SPAN_DEGREES * 3.14159265358979323846 / 180.0);
    double prev_position = 0.0;                        // for finite-diff velocity
    bool prev_valid = false;
    // Cached pointers into states_/commands_ (stable std::map node addresses),
    // resolved once in on_init() so the 50 Hz read()/write() loops do no
    // string-keyed map lookups. nullptr when the interface is not declared.
    double * state_position = nullptr;
    double * state_velocity = nullptr;
    double * cmd_position = nullptr;

    // --- F3.2 / F3.3 / F3.6 runtime state ---
    int prev_ticks = 0;                 // tick of the previous good read (velocity jitter gate)
    int present_ticks = 0;              // last good read
    bool present_valid = false;
    StallRelief stall;                  // relief (gripper) or watch-only (arm S1..S3)
    bool stall_watch_only = false;      // relief off, flag only -> WARN in /diagnostics
    FeetechBus::Telemetry telem;
    bool telem_valid = false;
  };

  /// Commanded goal in ticks (clamped, rounded). False when no valid command.
  bool commanded_ticks(const ServoJoint & j, int & ticks) const;
  static double steady_now();
  /// Torque off on every servo (best effort) and close the port.
  void shutdown_bus();
  void publish_fault(bool fault);
  void publish_diagnostics(double now, bool fault);
  void publish_diagnostics_impl(double now, bool fault);

  double rad_to_ticks(const ServoJoint & j, double rad) const;
  double ticks_to_rad(const ServoJoint & j, double ticks) const;

  FeetechBus bus_;
  std::string serial_port_ = "/dev/ttyTHS1";
  int baud_rate_ = 1000000;
  // Whether servos reply to WRITE instructions (SCS status-return level).
  // Default true = wait for/consume the status packet after every write,
  // exactly the pre-existing behavior. Set the `expect_write_replies` hardware
  // param to false ONLY after configuring the servos' SRM register for
  // no-reply mode on writes — then write() skips the reply-wait entirely
  // (saves up to ~12 ms per servo per 50 Hz cycle). Needs HW validation.
  bool expect_write_replies_ = true;

  // Generic per-(joint,interface) storage. std::map gives stable element
  // addresses across inserts, which the exported Handles point into.
  std::map<std::string, std::map<std::string, double>> commands_;
  std::map<std::string, std::map<std::string, double>> states_;

  std::vector<ServoJoint> servo_joints_;  // subset of joints with a servo_id

  // Loss detection (pure state machine, steady-clock seconds).
  ServoHealth health_;
  bool fault_latched_ = false;  // set by on_error from ACTIVE; cleared only by a process restart
  bool active_ = false;  // ACTIVE with the port open: detection runs only then
  HealthVerdict last_verdict_;

  // Telemetry round-robin (one 4-byte read per slot) + 1 Hz publish.
  std::size_t telem_next_ = 0;
  double telem_last_ = 0.0;
  double diag_last_ = 0.0;
  double telem_period_s_ = 0.2;  // 1 / number of servos -> each servo once per second

  // Fault reporting node: owned by the plugin, never spun (publishers need no
  // executor), created in on_init().
  rclcpp::Node::SharedPtr diag_node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr fault_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;

  // Virtual (non-servo) joint mirror list: state <- command pointer pairs,
  // precomputed in on_init() so read() avoids per-cycle name scans.
  std::vector<std::pair<double *, double *>> mirror_pairs_;
};

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__JETANK_SERIAL_HARDWARE_HPP_
