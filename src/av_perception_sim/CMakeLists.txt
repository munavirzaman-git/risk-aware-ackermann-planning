cmake_minimum_required(VERSION 3.8)
project(av_perception_sim)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(av_interfaces REQUIRED)
find_package(av_local_planning REQUIRED)
find_package(av_prediction REQUIRED)
find_package(av_risk REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
# Gazebo transport/messages through the ROS 2 Jazzy vendor packages (same pattern as ros_gz_bridge)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

add_executable(traffic_node src/traffic_node.cpp)
target_link_libraries(traffic_node
  av_local_planning::av_local_planning
  av_prediction::av_prediction
  av_risk::av_risk
  rclcpp::rclcpp
  ${av_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  gz-transport::core
  gz-msgs::core
)
install(TARGETS traffic_node DESTINATION lib/${PROJECT_NAME})
ament_package()
