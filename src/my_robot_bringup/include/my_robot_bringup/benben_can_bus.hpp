#ifndef MY_ROBOT_BRINGUP__BENBEN_CAN_BUS_HPP_
#define MY_ROBOT_BRINGUP__BENBEN_CAN_BUS_HPP_

#include "my_robot_bringup/benben_parser.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace my_robot_bringup
{

class BenbenCanBus
{
public:
  /// motor_ids: 每个关节对应的达妙 CAN ID（例如 1,2,3,4）
  explicit BenbenCanBus(const std::vector<int> & motor_ids);
  ~BenbenCanBus();

  BenbenCanBus(const BenbenCanBus &) = delete;
  BenbenCanBus & operator=(const BenbenCanBus &) = delete;

  bool open(const std::string & interface_name);
  void close();
  bool is_open() const;

  bool enable_motor(int motor_id);
  bool disable_motor(int motor_id);
  bool send_bitrate_command(int motor_id, float position, float velocity);

  bool get_feedback(int motor_id, BenbenFeedback & feedback) const;
  bool has_feedback(int motor_id) const;
  bool feedback_age_seconds(int motor_id, double & age_seconds) const;
  std::string last_error() const;

private:
  bool send_frame(int can_id, const std::array<uint8_t, 8> & data);
  void receive_loop();
  int index_of(int motor_id) const;
  void set_last_error(const std::string & error) const;

  std::vector<int> motor_ids_;
  std::unordered_map<int, size_t> motor_id_to_index_;
  int socket_fd_;
  std::atomic<bool> running_;
  std::thread receive_thread_;

  mutable std::mutex feedback_mutex_;
  std::vector<BenbenFeedback> feedback_cache_;
  std::vector<bool> feedback_valid_;
  std::vector<double> last_total_angles_;
  std::vector<std::chrono::steady_clock::time_point> feedback_times_;

  mutable std::mutex error_mutex_;
  mutable std::string last_error_;
};

}  // namespace my_robot_bringup

#endif  // MY_ROBOT_BRINGUP__BENBEN_CAN_BUS_HPP_
