#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <piper_x_driver/controller.hpp>
#include <piper_x_driver/socketcan_arm.hpp>

namespace piper_control {

// controller_manager owns the only motion loop and all six position resources.
// The native library retains CAN decoding, compensation and button arbitration.
class PiperSystem final : public hardware_interface::SystemInterface {
public:
  ~PiperSystem() override;
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> &, const std::vector<std::string> &) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> &, const std::vector<std::string> &) override;

private:
  using Vec = std::array<double, 6>;
  using Switch = controller_manager_msgs::srv::SwitchController;
  static double now();
  void sample();
  void hold();
  void inhibit(const std::string &);
  void enable(bool);
  void freedrive(bool);
  void teardown();
  void publish();
  void request_controller_stop();
  void declare_impedance_parameters();
  size_t own_interfaces(const std::vector<std::string> &) const;
  std::string parameter(const std::string &, const std::string & fallback = "") const;

  std::recursive_mutex mutex_;
  Vec position_{}, velocity_{}, effort_{}, command_{}, held_{}, lower_{}, upper_{};
  Vec firmware_position_{};
  Vec kp_{{51., 64., 60., 32., 3., 3.}}, kd_{{10.375, 12.12, 6.32, .53, .3, .08}};
  Vec freedrive_kd_{};
  uint64_t impedance_revision_{0}, applied_impedance_revision_{0};
  bool impedance_applied_{false};
  bool simulation_{true}, configured_{false}, enabled_{false}, armed_{false};
  bool claimed_{false}, freedrive_{false}, connected_{false}, active_{false};
  bool physical_active_{false}, physical_pending_{false}, stop_requested_{false};
  uint64_t generation_{0};
  uint64_t watchdog_generation_{0};
  bool watchdog_enabled_{false};
  double heartbeat_received_{0.};
  double max_velocity_{0.}, feedback_age_{0.}, last_read_{0.}, loop_rate_{0.};
  std::string fault_, namespace_;
  int identity_fd_{-1};
  std::unique_ptr<piper_x_driver::FleetConfig> fleet_;
  std::unique_ptr<piper_x_driver::SocketCanArm> arm_;
  std::unique_ptr<piper_x_driver::Controller> native_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_, freedrive_srv_, simulate_button_srv_, watchdog_srv_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr heartbeat_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Client<Switch>::SharedPtr switch_client_;
  bool switch_pending_{false};
};

}  // namespace piper_control
