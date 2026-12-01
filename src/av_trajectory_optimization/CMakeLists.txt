cmake_minimum_required(VERSION 3.8)
project(av_trajectory_optimization)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(av_core REQUIRED)
find_package(av_local_planning REQUIRED)
find_package(rclcpp REQUIRED)
find_package(av_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
# CasADi 3.8.2 built from source with IPOPT + MUMPS into ~/opt/casadi (override with -Dcasadi_DIR=...).
find_package(casadi REQUIRED HINTS $ENV{HOME}/opt/casadi $ENV{HOME}/opt/casadi/lib/cmake/casadi)
if(TARGET casadi::casadi)
  set(CASADI_TARGET casadi::casadi)
else()
  set(CASADI_TARGET casadi)
endif()
message(STATUS "av_trajectory_optimization: CasADi from ${casadi_DIR}")

# Refiner library + refinement step (refine -> planner validate): no ROS dependency.
add_library(${PROJECT_NAME} SHARED src/trajectory_refiner.cpp src/refinement.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
# CasADi headers trigger -Wunused-parameter; treat them as system headers.
get_target_property(_cas_inc ${CASADI_TARGET} INTERFACE_INCLUDE_DIRECTORIES)
if(_cas_inc)
  target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${_cas_inc})
endif()
target_link_libraries(${PROJECT_NAME} PUBLIC ${CASADI_TARGET} av_local_planning::av_local_planning)
set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

add_executable(refine_compare src/refine_compare_main.cpp)
target_link_libraries(refine_compare ${PROJECT_NAME})
set_target_properties(refine_compare PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
add_executable(refine_closed_loop src/refine_closed_loop_main.cpp)
target_link_libraries(refine_closed_loop ${PROJECT_NAME})
set_target_properties(refine_closed_loop PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
# Planner node with refinement (node class is header-only in av_local_planning)
add_executable(refined_local_planner_node src/refined_local_planner_main.cpp)
target_link_libraries(refined_local_planner_node
  ${PROJECT_NAME}
  rclcpp::rclcpp
  ${av_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
)
set_target_properties(refined_local_planner_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS refine_compare refine_closed_loop refined_local_planner_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/compare_cpp_python.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_refiner test/test_refiner.cpp TIMEOUT 120)
  target_link_libraries(test_refiner ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(casadi av_local_planning)
ament_package()
