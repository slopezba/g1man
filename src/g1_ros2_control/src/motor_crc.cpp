// Adapted from Unitree's motor_crc_hg example.
// Copyright (c) 2020, Unitree Robotics.Co.Ltd. All rights reserved.
#include "motor_crc.hpp"

#include <array>
#include <cstdint>
#include <cstring>

namespace g1_ros2_control
{
namespace
{
uint32_t float_word(float value)
{
  uint32_t word;
  static_assert(sizeof(value) == sizeof(word));
  std::memcpy(&word, &value, sizeof(word));
  return word;
}

uint32_t crc_word(uint32_t crc, uint32_t word)
{
  constexpr uint32_t msb = 0x80000000u;
  constexpr uint32_t polynomial = 0x04c11db7u;
  for (uint32_t bit = msb; bit != 0; bit >>= 1) {
    const bool feedback = ((crc & msb) != 0) != ((word & bit) != 0);
    crc <<= 1;
    if (feedback) {
      crc ^= polynomial;
    }
  }
  return crc;
}
}  // namespace

void set_motor_crc(unitree_hg::msg::LowCmd & message)
{
  // Unitree hashes the aligned native layout, excluding the CRC field.
  uint32_t crc = crc_word(0xffffffffu, message.mode_pr | (uint32_t{message.mode_machine} << 8));
  for (const auto & motor : message.motor_cmd) {
    const std::array<uint32_t, 7> words{
      motor.mode, float_word(motor.q), float_word(motor.dq), float_word(motor.tau),
      float_word(motor.kp), float_word(motor.kd), motor.reserve};
    for (const auto word : words) {
      crc = crc_word(crc, word);
    }
  }
  for (const auto word : message.reserve) {
    crc = crc_word(crc, word);
  }
  message.crc = crc;
}
}  // namespace g1_ros2_control
