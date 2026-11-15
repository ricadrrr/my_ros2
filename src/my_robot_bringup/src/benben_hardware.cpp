#include "my_robot_bringup/benben_hardware.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <sstream>
#include <thread>

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace my_robot_bringup
{

namespace
{

bool parse_double_list(const std::string & text, std::vector<double> & values)
{
  values.clear();
  std::stringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ',')) {
    try {
      values.push_back(std::stod(item));
    } catch (const std::exception &) {
      return false;
    }
  }
  return true;
}

}  // namespace

// ──────────────────────────────────────────────────
// 构造 / 析构
// ──────────────────────────────────────────────────

BenbenHardware::BenbenHardware()
: use_sim_(false),
  can_interface_("can0"),
  feedback_timeout_sec_(0.5),
  max_command_velocity_(0.2),
  sim_state_received_(false)
{
  for (int i = 0; i < 4; i++) {
    sim_cached_positions_[i] = 0.0;
    sim_cached_velocities_[i] = 0.0;
  }
}

BenbenHardware::~BenbenHardware()
{
  sim_running_ = false;
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  // 只有进程退出才停保持线程并失能；轨迹中止绝不能走到这里
  stop_hold_thread();
  disable_all_motors();
  if (can_bus_) {
    can_bus_->close();
    can_bus_.reset();
  }
}

// ──────────────────────────────────────────────────
// 生命周期
// ──────────────────────────────────────────────────

CallbackReturn BenbenHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  auto it = info_.hardware_parameters.find("use_sim");
  if (it != info_.hardware_parameters.end() && it->second == "true") {
    use_sim_ = true;
  }

  size_t num_joints = info_.joints.size();
  motor_ids_.resize(num_joints);
  joint_offsets_.resize(num_joints, 0.0);
  joint_directions_.resize(num_joints, 1.0);
  joint_lower_limits_.resize(num_joints, -std::numeric_limits<double>::infinity());
  joint_upper_limits_.resize(num_joints, std::numeric_limits<double>::infinity());
  // 达妙默认 CAN ID 从 1 开始（与 cansend 001/002/003/004 一致）
  for (size_t i = 0; i < num_joints; ++i) {
    motor_ids_[i] = static_cast<int>(i) + 1;
  }

  if (!use_sim_ && !configure_real_hardware_parameters()) {
    return CallbackReturn::ERROR;
  }

  hw_positions_.resize(num_joints, 0.0);
  hw_velocities_.resize(num_joints, 0.0);
  hw_commands_pos_.resize(num_joints, 0.0);
  hw_commands_vel_.resize(num_joints, 0.0);
  hold_positions_.resize(num_joints, 0.0);

  RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
    "on_init: %zu joints, use_sim=%s, can_interface=%s",
    num_joints, use_sim_ ? "true" : "false", can_interface_.c_str());

  return CallbackReturn::SUCCESS;
}

CallbackReturn BenbenHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (use_sim_) {
    // 仿真：只发 cmd_pos；状态开环回填命令值。
    // 不订 /joint_states，避免和 broadcaster/Gazebo 抢话题导致时动时不动。
    sim_node_ = std::make_shared<rclcpp::Node>("benben_hardware_sim");

    for (size_t i = 0; i < info_.joints.size(); i++) {
      std::string topic = "/benben/" + info_.joints[i].name + "/cmd_pos";
      auto pub = sim_node_->create_publisher<std_msgs::msg::Float64>(topic, 10);
      cmd_pubs_.push_back(pub);
      RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
        "Sim publisher: %s", topic.c_str());
    }

    RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
      "Simulation mode: open-loop state + cmd_pos to Gazebo");
  } else {
    can_bus_ = std::make_unique<BenbenCanBus>(motor_ids_);
    if (!can_bus_->open(can_interface_)) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Failed to open CAN interface %s: %s",
        can_interface_.c_str(), can_bus_->last_error().c_str());
      return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
      "Real hardware mode: opened SocketCAN interface %s",
      can_interface_.c_str());

    // 打开 CAN 后立刻使能（仅此处允许先失能清故障）
    if (!enable_all_motors(true)) {
      return CallbackReturn::ERROR;
    }
    {
      std::lock_guard<std::mutex> lock(hold_mutex_);
      hold_positions_ = hw_positions_;
    }
    // 后台一直发保持指令：轨迹被掐断 / deactivate 也不停、不失能
    start_hold_thread();
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn BenbenHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 用当前反馈初始化命令，避免 activate 时把目标猛拉到 0
  if (!use_sim_ && can_bus_) {
    std::lock_guard<std::mutex> lock(hold_mutex_);
    for (size_t i = 0; i < info_.joints.size(); i++) {
      BenbenFeedback feedback;
      if (can_bus_->get_feedback(motor_ids_[i], feedback)) {
        const double raw = feedback.total_angle - joint_offsets_[i];
        hw_positions_[i] = joint_directions_[i] * raw;
        hw_velocities_[i] = joint_directions_[i] * feedback.velocity;
      }
      hw_commands_pos_[i] = hw_positions_[i];
      hw_commands_vel_[i] = 0.0;
      hold_positions_[i] = hw_positions_[i];
    }
    // 运动中禁止先失能；只补发使能帧
    if (!enable_all_motors(false)) {
      return CallbackReturn::ERROR;
    }
  } else {
    std::fill(hw_commands_pos_.begin(), hw_commands_pos_.end(), 0.0);
    std::fill(hw_commands_vel_.begin(), hw_commands_vel_.end(), 0.0);
    std::fill(hw_positions_.begin(), hw_positions_.end(), 0.0);
    std::fill(hw_velocities_.begin(), hw_velocities_.end(), 0.0);
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn BenbenHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (use_sim_) {
    sim_running_ = false;
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    cmd_pubs_.clear();
    joint_state_sub_.reset();
    sim_node_.reset();
    sim_state_received_ = false;
  } else {
    // 危险：绝不能在这里失能。轨迹 CONTROL_FAILED / controller 重启都会 deactivate，
    // 失能会掉臂砸人。保持线程继续发当前 hold 姿态，只在进程退出时失能。
    RCLCPP_WARN(
      rclcpp::get_logger("BenbenHardware"),
      "on_deactivate: motors STAY ENABLED and holding pose (safe)");
  }
  return CallbackReturn::SUCCESS;
}

// ──────────────────────────────────────────────────
// 接口声明
// ──────────────────────────────────────────────────

std::vector<hardware_interface::StateInterface>
BenbenHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(
      info_.joints[i].name,
      hardware_interface::HW_IF_POSITION,
      &hw_positions_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name,
      hardware_interface::HW_IF_VELOCITY,
      &hw_velocities_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
BenbenHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> cmd_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    cmd_interfaces.emplace_back(
      info_.joints[i].name,
      hardware_interface::HW_IF_POSITION,
      &hw_commands_pos_[i]);
    cmd_interfaces.emplace_back(
      info_.joints[i].name,
      hardware_interface::HW_IF_VELOCITY,
      &hw_commands_vel_[i]);
  }
  return cmd_interfaces;
}

// ──────────────────────────────────────────────────
// read() — 读硬件状态
// ──────────────────────────────────────────────────

hardware_interface::return_type BenbenHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (use_sim_) {
    // 状态在 write() 开环更新
    return hardware_interface::return_type::OK;
  } else if (can_bus_) {
    for (size_t i = 0; i < info_.joints.size(); i++) {
      double feedback_age = 0.0;
      if (can_bus_->feedback_age_seconds(motor_ids_[i], feedback_age) &&
        feedback_age > feedback_timeout_sec_)
      {
        // 绝不能 return ERROR：会触发硬件 deactivate → 失能 → 机械臂掉下来
        // 尝试补发使能（不先失能），并保持最后位置
        {
          static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
          RCLCPP_ERROR_THROTTLE(
            rclcpp::get_logger("BenbenHardware"),
            steady_clock, 1000,
            "Feedback timeout motor %d: %.3f s — 可能已故障，补发使能并保持姿态",
            motor_ids_[i], feedback_age);
        }
        can_bus_->enable_motor(motor_ids_[i]);
        continue;
      }

      BenbenFeedback feedback;
      if (can_bus_->get_feedback(motor_ids_[i], feedback)) {
        // 软件角 = direction * (电机角 - offset)
        const double raw = feedback.total_angle - joint_offsets_[i];
        hw_positions_[i] = joint_directions_[i] * raw;
        hw_velocities_[i] = joint_directions_[i] * feedback.velocity;
        // 噪声可能略超限位（如 J2 上限 0），MoveIt 会报 START_STATE_INVALID(-26)
        constexpr double kEps = 1e-3;
        const double lo = joint_lower_limits_[i] + kEps;
        const double hi = joint_upper_limits_[i] - kEps;
        if (lo < hi) {
          hw_positions_[i] = std::clamp(hw_positions_[i], lo, hi);
        }
      }
    }
  }
  return hardware_interface::return_type::OK;
}

// ──────────────────────────────────────────────────
// write() — 发指令到硬件
// ──────────────────────────────────────────────────

hardware_interface::return_type BenbenHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (use_sim_) {
    for (size_t i = 0; i < info_.joints.size(); i++) {
      auto msg = std_msgs::msg::Float64();
      msg.data = hw_commands_pos_[i];
      cmd_pubs_[i]->publish(msg);
      hw_positions_[i] = hw_commands_pos_[i];
      hw_velocities_[i] = hw_commands_vel_[i];
    }
  } else if (can_bus_) {
    // 只更新保持目标；CAN 发送由 hold 线程负责（中止轨迹后仍持续保持）
    std::lock_guard<std::mutex> lock(hold_mutex_);
    for (size_t i = 0; i < info_.joints.size(); i++) {
      hold_positions_[i] = std::clamp(
        hw_commands_pos_[i], joint_lower_limits_[i], joint_upper_limits_[i]);
    }
  }
  return hardware_interface::return_type::OK;
}

void BenbenHardware::start_hold_thread()
{
  if (hold_running_) {
    return;
  }
  hold_running_ = true;
  hold_thread_ = std::thread(&BenbenHardware::hold_loop, this);
  RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
    "Hold thread started (motors keep torque even if trajectory aborts)");
}

void BenbenHardware::stop_hold_thread()
{
  hold_running_ = false;
  if (hold_thread_.joinable()) {
    hold_thread_.join();
  }
}

void BenbenHardware::send_hold_commands_locked()
{
  if (!can_bus_) {
    return;
  }
  for (size_t i = 0; i < info_.joints.size(); i++) {
    const double cmd = hold_positions_[i];
    const double fb = hw_positions_[i];
    const double err = std::abs(cmd - fb);

    // 上一版：小误差用反馈角 + 小速度保持（vel=0 容易托不住）
    double send_pos = cmd;
    double motor_vel = max_command_velocity_;
    if (err < 0.025) {
      send_pos = fb;
      motor_vel = 0.03;
    } else if (err < 0.15) {
      motor_vel = std::max(0.06, max_command_velocity_ * (err / 0.15));
    }

    const double motor_pos =
      joint_directions_[i] * send_pos + joint_offsets_[i];
    if (!can_bus_->send_bitrate_command(
        motor_ids_[i],
        static_cast<float>(motor_pos),
        static_cast<float>(motor_vel)))
    {
      static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("BenbenHardware"),
        steady_clock, 1000,
        "Hold send failed motor %d: %s",
        motor_ids_[i], can_bus_->last_error().c_str());
    }
  }
}

void BenbenHardware::hold_loop()
{
  int tick = 0;
  while (hold_running_) {
    {
      std::lock_guard<std::mutex> lock(hold_mutex_);
      send_hold_commands_locked();
    }
    // 约 1 秒补一次使能（绝不先失能）
    if ((tick++ % 100) == 0 && can_bus_) {
      for (const auto motor_id : motor_ids_) {
        can_bus_->enable_motor(motor_id);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

bool BenbenHardware::enable_all_motors(bool clear_fault_first)
{
  if (use_sim_ || !can_bus_) {
    RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
      "enable_all_motors: no CAN bus (use_sim=%s, can_bus=%s)",
      use_sim_ ? "true" : "false", can_bus_ ? "ok" : "null");
    return false;
  }

  // 仅启动时允许先失能；运动中禁止，否则机械臂会摔下来
  if (clear_fault_first) {
    for (const auto motor_id : motor_ids_) {
      can_bus_->disable_motor(motor_id);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  for (const auto motor_id : motor_ids_) {
    bool enabled = false;
    for (int attempt = 1; attempt <= 3; ++attempt) {
      if (can_bus_->enable_motor(motor_id) && can_bus_->enable_motor(motor_id)) {
        enabled = true;
        break;
      }
      RCLCPP_WARN(rclcpp::get_logger("BenbenHardware"),
        "Enable motor %d attempt %d failed: %s",
        motor_id, attempt, can_bus_->last_error().c_str());
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (!enabled) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Failed to enable motor %d (check: sudo ip link set can0 up type can bitrate 1000000)",
        motor_id);
      return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
      "Enabled motor %d", motor_id);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
    "All motors enabled");
  return true;
}

void BenbenHardware::disable_all_motors()
{
  if (use_sim_ || !can_bus_) {
    return;
  }
  for (const auto motor_id : motor_ids_) {
    if (!can_bus_->disable_motor(motor_id)) {
      RCLCPP_WARN(rclcpp::get_logger("BenbenHardware"),
        "Failed to disable motor %d: %s",
        motor_id, can_bus_->last_error().c_str());
    } else {
      RCLCPP_INFO(rclcpp::get_logger("BenbenHardware"),
        "Disabled motor %d", motor_id);
    }
  }
}

bool BenbenHardware::configure_real_hardware_parameters()
{
  auto interface_it = info_.hardware_parameters.find("can_interface");
  if (interface_it != info_.hardware_parameters.end() && !interface_it->second.empty()) {
    can_interface_ = interface_it->second;
  }

  auto motor_ids_it = info_.hardware_parameters.find("motor_ids");
  if (motor_ids_it == info_.hardware_parameters.end() || motor_ids_it->second.empty()) {
    return true;
  }

  std::vector<int> parsed_ids;
  std::stringstream stream(motor_ids_it->second);
  std::string item;
  while (std::getline(stream, item, ',')) {
    try {
      parsed_ids.push_back(std::stoi(item));
    } catch (const std::exception &) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Invalid motor_ids value: %s", motor_ids_it->second.c_str());
      return false;
    }
  }

  if (parsed_ids.size() != info_.joints.size()) {
    RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
      "motor_ids count (%zu) must match joint count (%zu)",
      parsed_ids.size(), info_.joints.size());
    return false;
  }

  motor_ids_ = parsed_ids;

  auto offsets_it = info_.hardware_parameters.find("joint_offsets");
  if (offsets_it != info_.hardware_parameters.end() && !offsets_it->second.empty()) {
    std::vector<double> parsed_offsets;
    std::stringstream offset_stream(offsets_it->second);
    std::string offset_item;
    while (std::getline(offset_stream, offset_item, ',')) {
      try {
        parsed_offsets.push_back(std::stod(offset_item));
      } catch (const std::exception &) {
        RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
          "Invalid joint_offsets value: %s", offsets_it->second.c_str());
        return false;
      }
    }

    if (parsed_offsets.size() != info_.joints.size()) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "joint_offsets count (%zu) must match joint count (%zu)",
        parsed_offsets.size(), info_.joints.size());
      return false;
    }

    joint_offsets_ = parsed_offsets;
  }

  auto directions_it = info_.hardware_parameters.find("joint_directions");
  if (directions_it != info_.hardware_parameters.end() && !directions_it->second.empty()) {
    std::vector<double> parsed_dirs;
    if (!parse_double_list(directions_it->second, parsed_dirs)) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Invalid joint_directions value: %s", directions_it->second.c_str());
      return false;
    }
    if (parsed_dirs.size() != info_.joints.size()) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "joint_directions count (%zu) must match joint count (%zu)",
        parsed_dirs.size(), info_.joints.size());
      return false;
    }
    for (double d : parsed_dirs) {
      if (d != 1.0 && d != -1.0) {
        RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
          "joint_directions entries must be +1 or -1, got %f", d);
        return false;
      }
    }
    joint_directions_ = parsed_dirs;
  }

  auto timeout_it = info_.hardware_parameters.find("feedback_timeout");
  if (timeout_it != info_.hardware_parameters.end() && !timeout_it->second.empty()) {
    try {
      feedback_timeout_sec_ = std::stod(timeout_it->second);
    } catch (const std::exception &) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Invalid feedback_timeout value: %s", timeout_it->second.c_str());
      return false;
    }

    if (feedback_timeout_sec_ <= 0.0) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "feedback_timeout must be positive, got %.3f", feedback_timeout_sec_);
      return false;
    }
  }

  auto lower_limits_it = info_.hardware_parameters.find("joint_lower_limits");
  if (lower_limits_it != info_.hardware_parameters.end() && !lower_limits_it->second.empty()) {
    std::vector<double> parsed_limits;
    if (!parse_double_list(lower_limits_it->second, parsed_limits)) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Invalid joint_lower_limits value: %s", lower_limits_it->second.c_str());
      return false;
    }
    if (parsed_limits.size() != info_.joints.size()) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "joint_lower_limits count (%zu) must match joint count (%zu)",
        parsed_limits.size(), info_.joints.size());
      return false;
    }
    joint_lower_limits_ = parsed_limits;
  }

  auto upper_limits_it = info_.hardware_parameters.find("joint_upper_limits");
  if (upper_limits_it != info_.hardware_parameters.end() && !upper_limits_it->second.empty()) {
    std::vector<double> parsed_limits;
    if (!parse_double_list(upper_limits_it->second, parsed_limits)) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Invalid joint_upper_limits value: %s", upper_limits_it->second.c_str());
      return false;
    }
    if (parsed_limits.size() != info_.joints.size()) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "joint_upper_limits count (%zu) must match joint count (%zu)",
        parsed_limits.size(), info_.joints.size());
      return false;
    }
    joint_upper_limits_ = parsed_limits;
  }

  auto max_velocity_it = info_.hardware_parameters.find("max_command_velocity");
  if (max_velocity_it != info_.hardware_parameters.end() && !max_velocity_it->second.empty()) {
    try {
      max_command_velocity_ = std::stod(max_velocity_it->second);
    } catch (const std::exception &) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "Invalid max_command_velocity value: %s", max_velocity_it->second.c_str());
      return false;
    }
    if (max_command_velocity_ <= 0.0) {
      RCLCPP_ERROR(rclcpp::get_logger("BenbenHardware"),
        "max_command_velocity must be positive, got %.3f", max_command_velocity_);
      return false;
    }
  }

  return true;
}

// ──────────────────────────────────────────────────
// 仿真回调
// ──────────────────────────────────────────────────

void BenbenHardware::sim_joint_state_callback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  for (size_t i = 0; i < info_.joints.size(); i++) {
    sim_cached_velocities_[i] = 0.0;
  }

  for (size_t m = 0; m < msg->name.size(); m++) {
    for (size_t i = 0; i < info_.joints.size(); i++) {
      if (msg->name[m] == info_.joints[i].name) {
        if (m < msg->position.size()) {
          sim_cached_positions_[i] = msg->position[m];
        }
        if (m < msg->velocity.size()) {
          sim_cached_velocities_[i] = msg->velocity[m];
        }
        break;
      }
    }
  }
  sim_state_received_ = true;
}

void BenbenHardware::sim_spin_loop()
{
  rclcpp::Rate rate(100);
  while (sim_running_ && rclcpp::ok()) {
    rclcpp::spin_some(sim_node_);
    rate.sleep();
  }
}

}  // namespace my_robot_bringup

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  my_robot_bringup::BenbenHardware,
  hardware_interface::SystemInterface)
