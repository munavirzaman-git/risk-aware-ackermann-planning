cmake_minimum_required(VERSION 3.8)
project(av_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(av_interfaces REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(av_local_planning REQUIRED)   # tracking benchmark: planner references (Phase 8 M2)
find_package(av_risk REQUIRED)
find_package(av_safety REQUIRED)        # Phase 9 M2: offline validator replay
# CasADi 3.8.2 built from source with IPOPT (Phase 6), for the MPC (override with -Dcasadi_DIR=...).
find_package(casadi REQUIRED HINTS $ENV{HOME}/opt/casadi $ENV{HOME}/opt/casadi/lib/cmake/casadi)
if(TARGET casadi::casadi)
  set(CASADI_TARGET casadi::casadi)
else()
  set(CASADI_TARGET casadi)
endif()

# Controller library: no ROS dependency. Pure Pursuit, Stanley, common interface, tracking simulator.
add_library(${PROJECT_NAME} SHARED
  src/pure_pursuit.cpp src/tracking.cpp src/geometric_controllers.cpp src/tracking_sim.cpp
  src/delay_compensation.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

# MPC (CasADi + IPOPT): separate library so the geometric controllers do not need CasADi.
add_library(${PROJECT_NAME}_mpc SHARED src/mpc_controller.cpp)
get_target_property(_cas_inc ${CASADI_TARGET} INTERFACE_INCLUDE_DIRECTORIES)
if(_cas_inc)
  # CasADi headers trigger -Wunused-parameter; treat them as system headers.
  target_include_directories(${PROJECT_NAME}_mpc SYSTEM PUBLIC ${_cas_inc})
endif()
target_link_libraries(${PROJECT_NAME}_mpc PUBLIC ${PROJECT_NAME} ${CASADI_TARGET})
set_target_properties(${PROJECT_NAME}_mpc PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

add_executable(pure_pursuit_node src/pure_pursuit_node.cpp)
target_link_libraries(pure_pursuit_node
  ${PROJECT_NAME}
  rclcpp::rclcpp
  ${av_interfaces_TARGETS}
  ${ackermann_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# Phase 8 M4b: ROS node for the three tracking controllers (controller:=pure_pursuit|stanley|mpc).
add_executable(tracking_controller_node src/tracking_controller_node.cpp)
target_link_libraries(tracking_controller_node
  ${PROJECT_NAME}_mpc
  rclcpp::rclcpp
  ${av_interfaces_TARGETS}
  ${ackermann_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
)
set_target_properties(tracking_controller_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS tracking_controller_node DESTINATION lib/${PROJECT_NAME})

# Tracking benchmark (M2/M3): planner plan sequences x controllers, multi-threaded.
find_package(Threads REQUIRED)
add_executable(tracking_benchmark src/tracking_benchmark_main.cpp)
target_link_libraries(tracking_benchmark ${PROJECT_NAME}_mpc av_local_planning::av_local_planning
  av_risk::av_risk Threads::Threads)
set_target_properties(tracking_benchmark PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS tracking_benchmark DESTINATION lib/${PROJECT_NAME})
add_executable(safety_replay src/safety_replay_main.cpp)
target_link_libraries(safety_replay av_safety::av_safety av_local_planning::av_local_planning
  av_risk::av_risk Threads::Threads)
install(TARGETS safety_replay DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/analyze_tracking.py scripts/plot_tracking_case.py scripts/analyze_m3.py
  scripts/analyze_m3b.py
  scripts/run_phase8_m3.sh DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_mpc
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS pure_pursuit_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pure_pursuit test/test_pure_pursuit.cpp)
  target_link_libraries(test_pure_pursuit ${PROJECT_NAME})
  ament_add_gtest(test_tracking test/test_tracking.cpp TIMEOUT 120)
  target_link_libraries(test_tracking ${PROJECT_NAME}_mpc)
  set_target_properties(test_tracking PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE BUILD_RPATH_USE_LINK_PATH TRUE)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(casadi)
ament_package()
