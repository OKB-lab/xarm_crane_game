cmake_minimum_required(VERSION 3.8)
project(xarm_crane_game)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(hand_control_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(xarm_msgs REQUIRED)

# rosidl_generate_interfaces(${PROJECT_NAME}
#   "msg/RobotMsg.msg"
#  )

add_executable(joy_to_servo_node src/xarm_joystick_crane.cpp)
ament_target_dependencies(
  joy_to_servo_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  control_msgs
  std_srvs
  hand_control_interfaces
  tf2
  xarm_msgs
)

install(TARGETS
  joy_to_servo_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
