cmake_minimum_required(VERSION 3.8)
project(av_global_planning)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(av_core REQUIRED)
find_package(av_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Planner library: no ROS dependency; global_planner_node is a thin ROS wrapper around it.
add_library(${PROJECT_NAME} SHARED
  src/hybrid_astar.cpp
  src/scenarios.cpp
  src/smoother.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC av_core::av_core)

add_executable(hybrid_astar_benchmark src/benchmark_main.cpp)
target_link_libraries(hybrid_astar_benchmark ${PROJECT_NAME})

add_executable(global_planner_node src/global_planner_node.cpp)
target_link_libraries(global_planner_node
  ${PROJECT_NAME}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${av_interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS hybrid_astar_benchmark global_planner_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/plan_route_client.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hybrid_astar test/test_hybrid_astar.cpp TIMEOUT 180)
  target_link_libraries(test_hybrid_astar ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(av_core)
ament_package()
