cmake_minimum_required(VERSION 3.8)
project(av_local_planning)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(av_core REQUIRED)
find_package(av_prediction REQUIRED)
find_package(av_risk REQUIRED)
find_package(av_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Planner library: no ROS dependency; local_planner_node is a thin ROS wrapper around it.
add_library(${PROJECT_NAME} SHARED
  src/road.cpp
  src/road_scenarios.cpp
  src/frenet_planner.cpp
  src/closed_loop.cpp
  src/traffic.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC av_core::av_core av_prediction::av_prediction av_risk::av_risk)

add_executable(frenet_benchmark src/benchmark_main.cpp)
target_link_libraries(frenet_benchmark ${PROJECT_NAME})
add_executable(frenet_closed_loop src/closed_loop_main.cpp)
target_link_libraries(frenet_closed_loop ${PROJECT_NAME})
add_executable(traffic_benchmark src/traffic_main.cpp)
target_link_libraries(traffic_benchmark ${PROJECT_NAME})
add_executable(policy_benchmark src/policy_benchmark_main.cpp)
target_link_libraries(policy_benchmark ${PROJECT_NAME})
find_package(Threads REQUIRED)
add_executable(risk_experiment src/risk_experiment_main.cpp)
target_link_libraries(risk_experiment ${PROJECT_NAME} Threads::Threads)
add_executable(dump_cases src/dump_cases_main.cpp)
target_link_libraries(dump_cases ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
add_executable(local_planner_node src/local_planner_node.cpp)
target_link_libraries(local_planner_node
  ${PROJECT_NAME}
  rclcpp::rclcpp
  ${av_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
)
install(TARGETS frenet_benchmark frenet_closed_loop traffic_benchmark policy_benchmark risk_experiment dump_cases local_planner_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frenet_planner test/test_frenet_planner.cpp TIMEOUT 120)
  target_link_libraries(test_frenet_planner ${PROJECT_NAME})
  ament_add_gtest(test_closed_loop test/test_closed_loop.cpp TIMEOUT 300)
  target_link_libraries(test_closed_loop ${PROJECT_NAME})
  ament_add_gtest(test_traffic test/test_traffic.cpp TIMEOUT 300)
  target_link_libraries(test_traffic ${PROJECT_NAME})
  ament_add_gtest(test_fallback test/test_fallback.cpp)
  target_link_libraries(test_fallback ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(av_core av_prediction av_risk)
ament_package()
