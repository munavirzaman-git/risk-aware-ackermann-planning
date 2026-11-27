cmake_minimum_required(VERSION 3.8)
project(av_vehicle_interface)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(av_core REQUIRED)

add_executable(vehicle_interface_node src/vehicle_interface_node.cpp)
target_include_directories(vehicle_interface_node PRIVATE include)
target_link_libraries(vehicle_interface_node
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${ackermann_msgs_TARGETS}
  av_core::av_core
)

install(TARGETS vehicle_interface_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_shaper test/test_command_shaper.cpp)
  target_include_directories(test_command_shaper PRIVATE include)
  target_link_libraries(test_command_shaper av_core::av_core)
endif()

ament_package()
