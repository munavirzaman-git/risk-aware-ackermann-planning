cmake_minimum_required(VERSION 3.8)
project(av_risk)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(av_core REQUIRED)
find_package(av_prediction REQUIRED)

# Chance constraints, manoeuvre calibration, calibration data: no ROS dependency.
add_library(${PROJECT_NAME} SHARED src/chance_constraint.cpp src/maneuver_calibration.cpp src/calibration_data.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen av_prediction::av_prediction)

add_executable(risk_eval src/risk_eval_main.cpp)
target_link_libraries(risk_eval ${PROJECT_NAME})
add_executable(fit_calibration src/fit_calibration_main.cpp)
target_link_libraries(fit_calibration ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS risk_eval fit_calibration DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_chance_constraint test/test_chance_constraint.cpp TIMEOUT 120)
  target_link_libraries(test_chance_constraint ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 av_prediction)
ament_package()
