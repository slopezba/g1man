#ifndef G1_ROS2_CONTROL__MOTOR_CRC_HPP_
#define G1_ROS2_CONTROL__MOTOR_CRC_HPP_

#include <unitree_hg/msg/low_cmd.hpp>

namespace g1_ros2_control
{
void set_motor_crc(unitree_hg::msg::LowCmd & message);
}

#endif
