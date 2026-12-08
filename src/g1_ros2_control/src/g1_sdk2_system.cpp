#include "g1_ros2_control/arm_command.hpp"
#include "motor_crc.hpp"

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <unitree_hg/msg/low_state.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace g1_ros2_control
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using unitree_hg::msg::LowCmd;
using unitree_hg::msg::LowState;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace
{
constexpr size_t first_arm = 15;
constexpr size_t motor_count = 29;
constexpr size_t weight_index = 29;
constexpr std::array<const char *, 10> imu_interfaces{
  "orientation.x", "orientation.y", "orientation.z", "orientation.w",
  "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
  "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};

double number(const std::string & text)
{
  size_t end = 0;
  const auto value = std::stod(text, &end);
  if (end != text.size() || !std::isfinite(value)) {
    throw std::invalid_argument("Invalid numeric parameter: " + text);
  }
  return value;
}

double elapsed(Clock::time_point from, Clock::time_point to)
{
  return std::chrono::duration<double>(to - from).count();
}
}  // namespace

class G1Sdk2System : public hardware_interface::SystemInterface
{
public:
  ~G1Sdk2System() override
  {
    spin_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    try {
      const auto param = [&info](const std::string & key, const std::string & fallback) {
        const auto it = info.hardware_parameters.find(key);
        return it == info.hardware_parameters.end() ? fallback : it->second;
      };
      timeout_ = number(param("lowstate_timeout", "0.2"));
      ramp_time_ = number(param("weight_ramp_time", "1.0"));
      if (timeout_ <= 0.0 || ramp_time_ < 0.0 || info.joints.size() != motor_count ||
        info.sensors.size() != 1)
      {
        throw std::invalid_argument("Expected 29 motors, one IMU and valid timeout/ramp durations");
      }
      for (const auto & joint : info.joints) {
        const double index = number(joint.parameters.at("motor_index"));
        if (index < 0 || index >= motor_count || std::floor(index) != index) {
          throw std::invalid_argument(joint.name + " has an invalid motor_index");
        }
        auto & motor = motors_[static_cast<size_t>(index)];
        if (!motor.name.empty()) {
          throw std::invalid_argument(joint.name + " has a duplicate motor_index");
        }
        motor.name = joint.name;
        const auto has = [](const auto & interfaces, const auto & name) {
          return std::count_if(interfaces.begin(), interfaces.end(), [&name](const auto & item) {
            return item.name == name;
          }) == 1;
        };
        if (joint.state_interfaces.size() != 3 ||
          !has(joint.state_interfaces, HW_IF_POSITION) ||
          !has(joint.state_interfaces, HW_IF_VELOCITY) ||
          !has(joint.state_interfaces, HW_IF_EFFORT))
        {
          throw std::invalid_argument(joint.name + " needs position, velocity and effort states");
        }
        if (index < first_arm) {
          if (!joint.command_interfaces.empty()) {
            throw std::invalid_argument(joint.name + " is not an arm motor");
          }
          continue;
        }
        if (joint.command_interfaces.size() != 2 ||
          !has(joint.command_interfaces, HW_IF_POSITION) ||
          !has(joint.command_interfaces, HW_IF_VELOCITY))
        {
          throw std::invalid_argument(joint.name + " needs position and velocity commands");
        }
        const auto position = std::find_if(
          joint.command_interfaces.begin(), joint.command_interfaces.end(),
          [](const auto & item) {return item.name == HW_IF_POSITION;});
        motor.arm.lower = number(position->min);
        motor.arm.upper = number(position->max);
        motor.kp = number(joint.parameters.at("kp"));
        motor.kd = number(joint.parameters.at("kd"));
        if (motor.arm.lower > motor.arm.upper || motor.kp < 0.0 || motor.kd < 0.0) {
          throw std::invalid_argument(joint.name + " has invalid limits or gains");
        }
        motor.position_key = joint.name + "/" + HW_IF_POSITION;
        motor.velocity_key = joint.name + "/" + HW_IF_VELOCITY;
      }
      const auto & sensor = info.sensors.front();
      if (sensor.state_interfaces.size() != imu_interfaces.size()) {
        throw std::invalid_argument("Expected ten IMU state interfaces");
      }
      for (const auto * name : imu_interfaces) {
        if (std::count_if(sensor.state_interfaces.begin(), sensor.state_interfaces.end(),
          [name](const auto & item) {return item.name == name;}) != 1)
        {
          throw std::invalid_argument(std::string("Missing IMU interface: ") + name);
        }
      }

      node_ = rclcpp::Node::make_shared(
        "g1_sdk2_transport", rclcpp::NodeOptions().use_global_arguments(false));
      // Best-effort reads match both best-effort and reliable state publishers.
      state_sub_ = node_->create_subscription<LowState>(
        param("lowstate_topic", "/lowstate"), rclcpp::SensorDataQoS().keep_last(1),
        [this](LowState::ConstSharedPtr message) {
          state_buffer_.writeFromNonRT(Sample{std::move(message), Clock::now()});
        });
      auto publisher = node_->create_publisher<LowCmd>(
        param("arm_sdk_topic", "/arm_sdk"), rclcpp::QoS(1));
      command_pub_ = std::make_unique<realtime_tools::RealtimePublisher<LowCmd>>(publisher);
      executor_.add_node(node_);
      spin_ = true;
      thread_ = std::thread([this]() {
        while (spin_ && rclcpp::ok()) {
          executor_.spin_once(20ms);
        }
      });
    } catch (const std::exception & error) {
      RCLCPP_ERROR(rclcpp::get_logger("G1Sdk2System"), "%s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (auto & motor : motors_) {
      interfaces.emplace_back(motor.name, HW_IF_POSITION, &motor.q);
      interfaces.emplace_back(motor.name, HW_IF_VELOCITY, &motor.dq);
      interfaces.emplace_back(motor.name, HW_IF_EFFORT, &motor.tau);
    }
    for (size_t i = 0; i < imu_interfaces.size(); ++i) {
      interfaces.emplace_back(info_.sensors.front().name, imu_interfaces[i], &imu_[i]);
    }
    return interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (size_t i = first_arm; i < motor_count; ++i) {
      auto & motor = motors_[i];
      interfaces.emplace_back(motor.name, HW_IF_POSITION, &motor.position);
      interfaces.emplace_back(motor.name, HW_IF_VELOCITY, &motor.velocity);
    }
    return interfaces;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto deadline = Clock::now() + 5s;
    while (Clock::now() < deadline && rclcpp::ok()) {
      if (copy_state()) {
        for (size_t i = first_arm; i < motor_count; ++i) {
          reset_command(motors_[i]);
        }
        ramp_start_ = Clock::now();
        active_ = true;
        return CallbackReturn::SUCCESS;
      }
      std::this_thread::sleep_for(10ms);
    }
    RCLCPP_ERROR(node_->get_logger(), "No fresh LowState received within 5 seconds");
    return CallbackReturn::ERROR;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    release_arms();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {
    release_arms();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    release_arms();
    return CallbackReturn::SUCCESS;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (copy_state()) {
      return return_type::OK;
    }
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), throttle_clock_, 1000, "LowState missing, invalid or older than %.3f s", timeout_);
    return return_type::ERROR;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    if (!active_ || elapsed(last_state_, Clock::now()) > timeout_) {
      return return_type::OK;
    }
    for (size_t i = first_arm; i < motor_count; ++i) {
      auto & motor = motors_[i];
      const double command = motor.mode == Mode::velocity ? motor.velocity : motor.position;
      motor.target_velocity = motor.arm.update(motor.mode, command, period.seconds());
    }
    publish(ramp_weight(elapsed(ramp_start_, Clock::now()), ramp_time_, 0.0, 1.0));
    return return_type::OK;
  }

  return_type prepare_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override
  {
    for (size_t i = first_arm; i < motor_count; ++i) {
      const auto & motor = motors_[i];
      const bool position = claimed(motor.position_key, motor.mode == Mode::position, start, stop);
      const bool velocity = claimed(motor.velocity_key, motor.mode == Mode::velocity, start, stop);
      if (position && velocity) {
        RCLCPP_ERROR(node_->get_logger(), "%s cannot claim both command modes", motor.name.c_str());
        return return_type::ERROR;
      }
    }
    return return_type::OK;
  }

  return_type perform_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override
  {
    for (size_t i = first_arm; i < motor_count; ++i) {
      auto & motor = motors_[i];
      const bool position = claimed(motor.position_key, motor.mode == Mode::position, start, stop);
      const bool velocity = claimed(motor.velocity_key, motor.mode == Mode::velocity, start, stop);
      const Mode next = velocity ? Mode::velocity : (position ? Mode::position : Mode::hold);
      if (next != motor.mode) {
        if (next != Mode::hold) {
          reset_command(motor);
        }
        motor.mode = next;
      }
    }
    return return_type::OK;
  }

private:
  struct Motor
  {
    std::string name, position_key, velocity_key;
    double q{0.0}, dq{0.0}, tau{0.0};
    double position{0.0}, velocity{0.0};
    double kp{0.0}, kd{0.0}, target_velocity{0.0};
    Mode mode{Mode::hold};
    ArmCommand arm;
  };

  struct Sample
  {
    LowState::ConstSharedPtr message;
    Clock::time_point received;
  };

  static bool claimed(
    const std::string & key, bool current, const std::vector<std::string> & start,
    const std::vector<std::string> & stop)
  {
    return std::find(start.begin(), start.end(), key) != start.end() ||
           (current && std::find(stop.begin(), stop.end(), key) == stop.end());
  }

  static void reset_command(Motor & motor)
  {
    motor.position = motor.q;
    motor.velocity = 0.0;
    motor.target_velocity = 0.0;
    motor.arm.reset(motor.q);
  }

  bool copy_state()
  {
    const auto & sample = *state_buffer_.readFromRT();
    if (!sample.message || elapsed(sample.received, Clock::now()) > timeout_) {
      return false;
    }
    const auto & state = *sample.message;
    for (size_t i = first_arm; i < motor_count; ++i) {
      if (!std::isfinite(state.motor_state[i].q)) {
        return false;
      }
    }
    last_state_ = sample.received;
    for (size_t i = 0; i < motor_count; ++i) {
      motors_[i].q = state.motor_state[i].q;
      motors_[i].dq = state.motor_state[i].dq;
      motors_[i].tau = state.motor_state[i].tau_est;
    }
    const auto & imu = state.imu_state;
    imu_ = {imu.quaternion[1], imu.quaternion[2], imu.quaternion[3], imu.quaternion[0],
      imu.gyroscope[0], imu.gyroscope[1], imu.gyroscope[2],
      imu.accelerometer[0], imu.accelerometer[1], imu.accelerometer[2]};
    return true;
  }

  bool publish(double weight)
  {
    if (!command_pub_->trylock()) {
      return false;
    }
    auto & message = command_pub_->msg_;
    for (size_t i = first_arm; i < motor_count; ++i) {
      auto & command = message.motor_cmd[i];
      const auto & motor = motors_[i];
      command.mode = 1;
      command.q = motor.arm.target;
      command.dq = motor.target_velocity;
      command.kp = motor.kp;
      command.kd = motor.kd;
      command.tau = 0.0;
    }
    message.motor_cmd[weight_index].q = weight;
    set_motor_crc(message);
    command_pub_->unlockAndPublish();
    return true;
  }

  void release_arms()
  {
    if (!active_) {
      return;
    }
    active_ = false;
    for (auto & motor : motors_) {
      motor.target_velocity = 0.0;
    }
    const auto start = Clock::now();
    const double from = ramp_weight(elapsed(ramp_start_, start), ramp_time_, 0.0, 1.0);
    auto now = start;
    while (rclcpp::ok() && elapsed(start, now) < ramp_time_ + 0.15) {
      const double weight = ramp_weight(elapsed(start, now), ramp_time_, from, 0.0);
      if (publish(weight) && weight == 0.0) {
        return;
      }
      std::this_thread::sleep_for(5ms);
      now = Clock::now();
    }
  }

  std::array<Motor, motor_count> motors_;
  std::array<double, imu_interfaces.size()> imu_{};
  realtime_tools::RealtimeBuffer<Sample> state_buffer_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<LowState>::SharedPtr state_sub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<LowCmd>> command_pub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> spin_{false};
  std::thread thread_;
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};
  Clock::time_point last_state_;
  Clock::time_point ramp_start_;
  double timeout_{0.2};
  double ramp_time_{1.0};
  bool active_{false};
};
}  // namespace g1_ros2_control

PLUGINLIB_EXPORT_CLASS(g1_ros2_control::G1Sdk2System, hardware_interface::SystemInterface)
