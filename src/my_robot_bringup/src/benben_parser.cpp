#include "my_robot_bringup/benben_parser.hpp"

#include <cmath>
#include <cstring>

namespace my_robot_bringup
{

std::array<uint8_t, 8> BenbenParser::enable_data()
{
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
}

std::array<uint8_t, 8> BenbenParser::disable_data()
{
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
}

std::array<uint8_t, 8> BenbenParser::pack_bitrate(float position, float velocity)
{
  std::array<uint8_t, 8> data{};
  std::memcpy(data.data(), &position, sizeof(float));
  std::memcpy(data.data() + sizeof(float), &velocity, sizeof(float));
  return data;
}

bool BenbenParser::unpack_feedback(
  const std::array<uint8_t, 8> & data,
  double last_total_angle,
  BenbenFeedback & feedback)
{
  const int motor_id = (data[0] >> 4) & 0x0F;
  const int error = data[0] & 0x0F;

  const uint16_t p_int =
    static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8) | data[2]);
  const uint16_t v_int =
    static_cast<uint16_t>((static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4));
  const uint16_t t_int =
    static_cast<uint16_t>(((data[4] & 0x0F) << 8) | data[5]);

  const double position = (static_cast<double>(p_int) / 65535.0) * RANGE + P_MIN;

  double delta = position - normalize_to_range(last_total_angle);
  if (delta > RANGE * 0.8) {
    delta -= RANGE;
  } else if (delta < -RANGE * 0.8) {
    delta += RANGE;
  }

  const double velocity =
    (static_cast<double>(v_int) / 4095.0) * (V_MAX - V_MIN) + V_MIN;
  const double torque = (static_cast<double>(t_int) - 2048.0) * 0.01465;

  feedback.id = motor_id;
  feedback.error = error;
  feedback.position = position;
  feedback.total_angle = last_total_angle + delta;
  feedback.velocity = velocity;
  feedback.torque = torque;
  feedback.current = std::abs(torque) * 0.1;
  feedback.mos_temperature = data[6];
  feedback.rotor_temperature = data[7];

  return true;
}

double BenbenParser::normalize_to_range(double value)
{
  double wrapped = std::fmod(value, RANGE);
  if (wrapped < 0.0) {
    wrapped += RANGE;
  }
  return wrapped;
}

}  // namespace my_robot_bringup
