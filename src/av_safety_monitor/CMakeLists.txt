cmake_minimum_required(VERSION 3.8)
project(av_safety_monitor)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(av_interfaces REQUIRED)
find_package(av_safety REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(trajectory_validator_node src/trajectory_validator_node.cpp)
target_link_libraries(trajectory_validator_node
  av_safety::av_safety
  rclcpp::rclcpp
  ${av_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
)
install(TARGETS trajectory_validator_node DESTINATION lib/${PROJECT_NAME})

ament_package()
