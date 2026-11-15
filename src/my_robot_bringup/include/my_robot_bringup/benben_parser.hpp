#ifndef MY_ROBOT_BRINGUP__BENBEN_PARSER_HPP_
#define MY_ROBOT_BRINGUP__BENBEN_PARSER_HPP_

#include <array>
#include <cstdint>

namespace my_robot_bringup
{

struct BenbenFeedback
{
  int id = 0;
  int error = 0;
  double position = 0.0;
  double total_angle = 0.0;
  double velocity = 0.0;
  double torque = 0.0;
  double current = 0.0;
  int mos_temperature = 0;
  int rotor_temperature = 0;
};

class BenbenParser
{
public:
  static constexpr double P_MIN = -12.5;
  static constexpr double P_MAX = 12.5;
  static constexpr double V_MIN = -30.0;
  static constexpr double V_MAX = 30.0;
  static constexpr double RANGE = P_MAX - P_MIN;

  static std::array<uint8_t, 8> enable_data();
  static std::array<uint8_t, 8> disable_data();

  // BitRate 模式：和 Python struct.pack("ff", pos, vel) 一致，发送两个 float32。
  static std::array<uint8_t, 8> pack_bitrate(float position, float velocity);

  // 解析达妙反馈帧。last_total_angle 用于把单圈位置展开为连续多圈角度。
  static bool unpack_feedback(
    const std::array<uint8_t, 8> & data,
    double last_total_angle,
    BenbenFeedback & feedback);

private:
  static double normalize_to_range(double value);
};

}  // namespace my_robot_bringup

#endif  // MY_ROBOT_BRINGUP__BENBEN_PARSER_HPP_
