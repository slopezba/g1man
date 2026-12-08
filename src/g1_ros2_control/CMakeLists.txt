cmake_minimum_required(VERSION 3.8)
project(g1_ros2_control)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(unitree_hg REQUIRED)

add_library(g1_sdk2_system SHARED src/g1_sdk2_system.cpp src/motor_crc.cpp)
target_compile_features(g1_sdk2_system PRIVATE cxx_std_17)
target_include_directories(g1_sdk2_system PRIVATE include)
ament_target_dependencies(g1_sdk2_system
  hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools unitree_hg)
pluginlib_export_plugin_description_file(hardware_interface g1_ros2_control.xml)
install(TARGETS g1_sdk2_system LIBRARY DESTINATION lib)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_command test/test_arm_command.cpp)
  target_compile_features(test_arm_command PRIVATE cxx_std_17)
  target_include_directories(test_arm_command PRIVATE include)
endif()

ament_package()
