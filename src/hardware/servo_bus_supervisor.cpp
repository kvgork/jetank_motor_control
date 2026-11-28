// servo_bus_supervisor — non-real-time companion of JetankSerialHardware.
//
// controller_manager 2.54 does NOT deactivate controllers when a hardware
// read() returns ERROR (they stay ACTIVE on frozen handles). The plugin
// therefore latches /servo_bus/fault itself; this node turns that fault into
// action:
//   fault true  -> /e_stop_request "servo:1" now and every 1 s while the fault
//                  holds; after switch_delay_s (default 0.5 s, so grasp_server
//                  can still cancel while the controller is active) call
//                  /controller_manager/switch_controller to deactivate
//                  gripper_controller, arm_controller, joint_state_broadcaster
//                  (BEST_EFFORT strictness).
//   fault false -> /e_stop_request "servo:0" once (the plugin publishes false
//                  after a successful on_activate, i.e. after a relaunch).

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using SwitchController = controller_manager_msgs::srv::SwitchController;

class ServoBusSupervisor : public rclcpp::Node
{
public:
  ServoBusSupervisor()
  : rclcpp::Node("servo_bus_supervisor")
  {
    const auto controllers = declare_parameter<std::vector<std::string>>(
      "deactivate_controllers",
      std::vector<std::string>{"gripper_controller", "arm_controller", "joint_state_broadcaster"});
    controllers_ = controllers;
    switch_delay_s_ = declare_parameter<double>("switch_delay_s", 0.5);
    const auto switch_service = declare_parameter<std::string>(
      "switch_service", "/controller_manager/switch_controller");
    const auto estop_topic = declare_parameter<std::string>("estop_topic", "/e_stop_request");

    // transient_local + depth 1: the last word ("servo:1" / "servo:0") also
    // reaches a late-starting subscriber; matches volatile subscribers too.
    estop_pub_ = create_publisher<std_msgs::msg::String>(
      estop_topic, rclcpp::QoS(1).reliable().transient_local());
    client_ = create_client<SwitchController>(switch_service);
    fault_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/servo_bus/fault", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {on_fault(msg->data);});

    // One 1 s timer does the e-stop re-publish and the switch retry; a
    // separate one-shot handles the initial 0.5 s delay.
    repeat_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {on_repeat();});
    repeat_timer_->cancel();
    RCLCPP_INFO(get_logger(), "servo_bus_supervisor up, waiting for /servo_bus/fault");
  }

private:
  void publish_estop(const char * text)
  {
    std_msgs::msg::String m;
    m.data = text;
    estop_pub_->publish(m);
  }

  void on_fault(bool fault)
  {
    if (fault) {
      if (fault_) {
        return;  // already handling
      }
      fault_ = true;
      switched_ = false;
      switch_in_flight_ = false;
      RCLCPP_ERROR(
        get_logger(), "servo bus fault: e-stop 'servo:1', controllers off in %.2f s",
        switch_delay_s_);
      publish_estop("servo:1");
      repeat_timer_->reset();
      delay_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(switch_delay_s_)),
        [this]() {
          delay_timer_->cancel();
          delay_done_ = true;
          try_switch();
        });
      delay_done_ = false;
    } else {
      repeat_timer_->cancel();
      if (delay_timer_) {
        delay_timer_->cancel();
      }
      fault_ = false;
      RCLCPP_INFO(get_logger(), "servo bus fault cleared: e-stop 'servo:0'");
      publish_estop("servo:0");
    }
  }

  void on_repeat()
  {
    if (!fault_) {
      return;
    }
    publish_estop("servo:1");
    if (delay_done_) {
      try_switch();  // retry until it went through
    }
  }

  void try_switch()
  {
    if (!fault_ || switched_ || switch_in_flight_) {
      return;
    }
    if (!client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "switch_controller not available yet, will retry");
      return;
    }
    auto req = std::make_shared<SwitchController::Request>();
    req->deactivate_controllers = controllers_;
    req->strictness = SwitchController::Request::BEST_EFFORT;
    req->activate_asap = false;
    req->timeout = rclcpp::Duration::from_seconds(2.0);
    switch_in_flight_ = true;
    client_->async_send_request(
      req, [this](rclcpp::Client<SwitchController>::SharedFuture fut) {
        switch_in_flight_ = false;
        const auto res = fut.get();
        if (res && res->ok) {
          switched_ = true;
          RCLCPP_ERROR(get_logger(), "controllers deactivated (fault stays latched)");
        } else {
          RCLCPP_WARN(get_logger(), "switch_controller was refused, will retry");
        }
      });
  }

  std::vector<std::string> controllers_;
  double switch_delay_s_ = 0.5;
  bool fault_ = false;
  bool switched_ = false;
  bool switch_in_flight_ = false;
  bool delay_done_ = false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr estop_pub_;
  rclcpp::Client<SwitchController>::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fault_sub_;
  rclcpp::TimerBase::SharedPtr repeat_timer_;
  rclcpp::TimerBase::SharedPtr delay_timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ServoBusSupervisor>());
  rclcpp::shutdown();
  return 0;
}
