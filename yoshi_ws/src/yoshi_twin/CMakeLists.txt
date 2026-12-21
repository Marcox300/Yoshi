cmake_minimum_required(VERSION 3.8)
project(yoshi_twin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

add_executable(yoshi_sim_node src/yoshi_sim_node.cpp)
ament_target_dependencies(yoshi_sim_node
  geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs tf2 tf2_ros)

add_executable(yoshi_twin_mirror src/yoshi_twin_mirror.cpp)
ament_target_dependencies(yoshi_twin_mirror
  geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs tf2 tf2_ros)

add_executable(yoshi_cli src/yoshi_cli.cpp)
ament_target_dependencies(yoshi_cli
  geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs)

add_executable(yoshi_test_jump src/yoshi_test_jump.cpp)
ament_target_dependencies(yoshi_test_jump
  geometry_msgs rclcpp sensor_msgs std_msgs)

install(TARGETS
  yoshi_sim_node
  yoshi_twin_mirror
  yoshi_cli
  yoshi_test_jump
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
