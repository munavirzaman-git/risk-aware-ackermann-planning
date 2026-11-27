cmake_minimum_required(VERSION 3.8)
project(av_state_estimation)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(av_core REQUIRED)

set(deps rclcpp::rclcpp ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS} tf2_ros::tf2_ros av_core::av_core)

add_executable(wheel_odometry_node src/wheel_odometry_node.cpp)
target_link_libraries(wheel_odometry_node ${deps})

add_executable(localization_noise_node src/localization_noise_node.cpp)
target_link_libraries(localization_noise_node ${deps})

install(TARGETS wheel_odometry_node localization_noise_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
