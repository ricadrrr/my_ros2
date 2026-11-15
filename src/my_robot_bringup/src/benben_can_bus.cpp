#include "my_robot_bringup/benben_can_bus.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace my_robot_bringup
{

BenbenCanBus::BenbenCanBus(const std::vector<int> & motor_ids)
: motor_ids_(motor_ids),
  socket_fd_(-1),
  running_(false),
  feedback_cache_(motor_ids.size()),
  feedback_valid_(motor_ids.size(), false),
  last_total_angles_(motor_ids.size(), 0.0),
  feedback_times_(motor_ids.size())
{
  for (size_t i = 0; i < motor_ids_.size(); ++i) {
    motor_id_to_index_[motor_ids_[i]] = i;
  }
}

BenbenCanBus::~BenbenCanBus()
{
  close();
}

bool BenbenCanBus::open(const std::string & interface_name)
{
  if (is_open()) {
    return true;
  }

  socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    set_last_error("socket(PF_CAN) failed: " + std::string(std::strerror(errno)));
    return false;
  }

  struct ifreq ifr {};
  std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
  if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    set_last_error("ioctl(SIOCGIFINDEX) failed for " + interface_name + ": " +
      std::string(std::strerror(errno)));
    close();
    return false;
  }

  struct sockaddr_can address {};
  address.can_family = AF_CAN;
  address.can_ifindex = ifr.ifr_ifindex;

  if (bind(socket_fd_, reinterpret_cast<struct sockaddr *>(&address), sizeof(address)) < 0) {
    set_last_error("bind(" + interface_name + ") failed: " + std::string(std::strerror(errno)));
    close();
    return false;
  }

  running_ = true;
  receive_thread_ = std::thread(&BenbenCanBus::receive_loop, this);
  return true;
}

void BenbenCanBus::close()
{
  running_ = false;

  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool BenbenCanBus::is_open() const
{
  return socket_fd_ >= 0;
}

bool BenbenCanBus::enable_motor(int motor_id)
{
  if (index_of(motor_id) < 0) {
    set_last_error("invalid motor id in enable_motor");
    return false;
  }
  return send_frame(motor_id, BenbenParser::enable_data());
}

bool BenbenCanBus::disable_motor(int motor_id)
{
  if (index_of(motor_id) < 0) {
    set_last_error("invalid motor id in disable_motor");
    return false;
  }
  return send_frame(motor_id, BenbenParser::disable_data());
}

bool BenbenCanBus::send_bitrate_command(int motor_id, float position, float velocity)
{
  if (index_of(motor_id) < 0) {
    set_last_error("invalid motor id in send_bitrate_command");
    return false;
  }
  // 达妙 BitRate/MIT 命令帧：CAN ID = 电机ID + 0x100
  return send_frame(motor_id + 0x100, BenbenParser::pack_bitrate(position, velocity));
}

bool BenbenCanBus::get_feedback(int motor_id, BenbenFeedback & feedback) const
{
  const int index = index_of(motor_id);
  if (index < 0) {
    return false;
  }

  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if (!feedback_valid_[static_cast<size_t>(index)]) {
    return false;
  }

  feedback = feedback_cache_[static_cast<size_t>(index)];
  return true;
}

bool BenbenCanBus::has_feedback(int motor_id) const
{
  const int index = index_of(motor_id);
  if (index < 0) {
    return false;
  }

  std::lock_guard<std::mutex> lock(feedback_mutex_);
  return feedback_valid_[static_cast<size_t>(index)];
}

bool BenbenCanBus::feedback_age_seconds(int motor_id, double & age_seconds) const
{
  const int index = index_of(motor_id);
  if (index < 0) {
    return false;
  }

  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if (!feedback_valid_[static_cast<size_t>(index)]) {
    return false;
  }

  const auto now = std::chrono::steady_clock::now();
  age_seconds = std::chrono::duration<double>(
    now - feedback_times_[static_cast<size_t>(index)]).count();
  return true;
}

std::string BenbenCanBus::last_error() const
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  return last_error_;
}

bool BenbenCanBus::send_frame(int can_id, const std::array<uint8_t, 8> & data)
{
  if (!is_open()) {
    set_last_error("CAN socket is not open");
    return false;
  }

  struct can_frame frame {};
  frame.can_id = static_cast<canid_t>(can_id);
  frame.can_dlc = 8;
  std::memcpy(frame.data, data.data(), data.size());

  const ssize_t bytes = ::write(socket_fd_, &frame, sizeof(frame));
  if (bytes != static_cast<ssize_t>(sizeof(frame))) {
    set_last_error("CAN write failed: " + std::string(std::strerror(errno)));
    return false;
  }

  return true;
}

void BenbenCanBus::receive_loop()
{
  while (running_) {
    fd_set read_set;
    FD_ZERO(&read_set);
    FD_SET(socket_fd_, &read_set);

    struct timeval timeout {};
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000;

    const int ready = select(socket_fd_ + 1, &read_set, nullptr, nullptr, &timeout);
    if (!running_) {
      break;
    }
    if (ready < 0) {
      if (errno != EINTR) {
        set_last_error("CAN select failed: " + std::string(std::strerror(errno)));
      }
      continue;
    }
    if (ready == 0 || !FD_ISSET(socket_fd_, &read_set)) {
      continue;
    }

    struct can_frame frame {};
    const ssize_t bytes = ::read(socket_fd_, &frame, sizeof(frame));
    if (bytes != static_cast<ssize_t>(sizeof(frame))) {
      set_last_error("CAN read failed: " + std::string(std::strerror(errno)));
      continue;
    }

    if (frame.can_dlc < 8) {
      continue;
    }

    std::array<uint8_t, 8> data{};
    std::memcpy(data.data(), frame.data, data.size());

    // 你这批电机反馈在 051~054。
    // 电机号优先用 CAN ID（需掩码，去掉 EFF/RTR 等标志位）。
    // 首字节是 11/12/13/14：低 4 位才是 1/2/3/4，高 4 位都是 1，不能用高 4 位。
    const canid_t can_id = frame.can_id & CAN_SFF_MASK;
    int motor_id = -1;
    if (can_id >= 0x51 && can_id <= 0x5F) {
      motor_id = static_cast<int>(can_id - 0x50);
    } else if (can_id == 0x000) {
      motor_id = data[0] & 0x0F;
    } else {
      continue;
    }
    const int index = index_of(motor_id);
    if (index < 0) {
      continue;
    }

    BenbenFeedback feedback;
    {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      if (!BenbenParser::unpack_feedback(
          data, last_total_angles_[static_cast<size_t>(index)], feedback))
      {
        continue;
      }
      feedback_cache_[static_cast<size_t>(index)] = feedback;
      feedback_valid_[static_cast<size_t>(index)] = true;
      last_total_angles_[static_cast<size_t>(index)] = feedback.total_angle;
      feedback_times_[static_cast<size_t>(index)] = std::chrono::steady_clock::now();
    }
  }
}

int BenbenCanBus::index_of(int motor_id) const
{
  const auto it = motor_id_to_index_.find(motor_id);
  if (it == motor_id_to_index_.end()) {
    return -1;
  }
  return static_cast<int>(it->second);
}

void BenbenCanBus::set_last_error(const std::string & error) const
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  last_error_ = error;
}

}  // namespace my_robot_bringup
