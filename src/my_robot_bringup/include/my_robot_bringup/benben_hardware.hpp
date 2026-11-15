#ifndef MY_ROBOT_BRINGUP__BENBEN_HARDWARE_HPP_
#define MY_ROBOT_BRINGUP__BENBEN_HARDWARE_HPP_

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <string>
#include <vector>
#include <memory>
#include <thread>
#include <mutex>
#include <atomic>

#include "my_robot_bringup/benben_can_bus.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

namespace my_robot_bringup
{

class BenbenHardware : public hardware_interface::SystemInterface
{
public:
  BenbenHardware();
  ~BenbenHardware();

  CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool use_sim_;
  std::string can_interface_;
  std::vector<int> motor_ids_;
  std::vector<double> joint_offsets_;
  std::vector<double> joint_directions_;
  std::vector<double> joint_lower_limits_;
  std::vector<double> joint_upper_limits_;
  double feedback_timeout_sec_;
  double max_command_velocity_;

  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_commands_pos_;
  std::vector<double> hw_commands_vel_;

  // 真机：后台持续发保持指令，轨迹中止/deactivate 也不失能、不掉臂
  std::vector<double> hold_positions_;
  std::mutex hold_mutex_;
  std::thread hold_thread_;
  std::atomic<bool> hold_running_{false};

  rclcpp::Node::SharedPtr sim_node_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  std::vector<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr> cmd_pubs_;
  std::thread spin_thread_;
  std::atomic<bool> sim_running_{false};

  std::mutex state_mutex_;
  double sim_cached_positions_[4];
  double sim_cached_velocities_[4];
  bool sim_state_received_;

  std::unique_ptr<BenbenCanBus> can_bus_;

  void disable_all_motors();
  bool enable_all_motors(bool clear_fault_first);
  void start_hold_thread();
  void stop_hold_thread();
  void hold_loop();
  void send_hold_commands_locked();
  void sim_joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void sim_spin_loop();

  bool configure_real_hardware_parameters();
};

}  // namespace my_robot_bringup

#endif  // MY_ROBOT_BRINGUP__BENBEN_HARDWARE_HPP_
