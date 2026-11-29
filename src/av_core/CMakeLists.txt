cmake_minimum_required(VERSION 3.8)
project(av_core)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# Pure C++ library: no rclcpp. ROS nodes link against this.
add_library(${PROJECT_NAME} SHARED
  src/vehicle_params.cpp
  src/kinematic_bicycle.cpp
  src/footprint.cpp
  src/ackermann_geometry.cpp
  src/se2.cpp
  src/reeds_shepp.cpp
  src/occupancy_grid.cpp
  src/footprint_checker.cpp
  src/cubic_spline.cpp
  src/reference_path.cpp
  src/frenet.cpp
  src/polynomial.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Plain (non-keyword) target_link_libraries to match ament_add_gtest internals.
  ament_add_gtest(test_vehicle_params test/test_vehicle_params.cpp)
  target_link_libraries(test_vehicle_params ${PROJECT_NAME})
  ament_add_gtest(test_kinematic_bicycle test/test_kinematic_bicycle.cpp)
  target_link_libraries(test_kinematic_bicycle ${PROJECT_NAME})
  ament_add_gtest(test_footprint test/test_footprint.cpp)
  target_link_libraries(test_footprint ${PROJECT_NAME})
  ament_add_gtest(test_ackermann_geometry test/test_ackermann_geometry.cpp)
  target_link_libraries(test_ackermann_geometry ${PROJECT_NAME})
  ament_add_gtest(test_se2 test/test_se2.cpp)
  target_link_libraries(test_se2 ${PROJECT_NAME})
  ament_add_gtest(test_reeds_shepp test/test_reeds_shepp.cpp)
  target_link_libraries(test_reeds_shepp ${PROJECT_NAME})
  ament_add_gtest(test_grid_collision test/test_grid_collision.cpp)
  target_link_libraries(test_grid_collision ${PROJECT_NAME})
  ament_add_gtest(test_reference_path test/test_reference_path.cpp)
  target_link_libraries(test_reference_path ${PROJECT_NAME})
  ament_add_gtest(test_frenet test/test_frenet.cpp)
  target_link_libraries(test_frenet ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
