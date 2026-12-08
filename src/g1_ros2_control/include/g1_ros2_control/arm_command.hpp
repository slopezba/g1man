#ifndef G1_ROS2_CONTROL__ARM_COMMAND_HPP_
#define G1_ROS2_CONTROL__ARM_COMMAND_HPP_

#include <algorithm>
#include <cmath>

namespace g1_ros2_control
{
enum class Mode {hold, position, velocity};

struct ArmCommand
{
  double lower{0.0};
  double upper{0.0};
  double target{0.0};

  void reset(double measured)
  {
    target = std::clamp(measured, lower, upper);
  }

  double update(Mode mode, double command, double period)
  {
    if (!std::isfinite(command)) {
      return 0.0;
    }
    if (mode == Mode::position) {
      target = std::clamp(command, lower, upper);
    }
    if (mode == Mode::velocity && std::isfinite(period) && period > 0.0) {
      target = std::clamp(target + command * period, lower, upper);
      return command;
    }
    return 0.0;
  }
};

inline double ramp_weight(double elapsed, double duration, double from, double to)
{
  const auto fraction = duration > 0.0 ? std::clamp(elapsed / duration, 0.0, 1.0) : 1.0;
  return from + (to - from) * fraction;
}
}  // namespace g1_ros2_control

#endif
