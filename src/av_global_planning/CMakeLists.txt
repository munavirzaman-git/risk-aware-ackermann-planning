cmake_minimum_required(VERSION 3.8)
project(av_global_planning)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(av_core REQUIRED)

# Planner library: no ROS dependency (the ROS node comes in milestone 4).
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

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS hybrid_astar_benchmark DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hybrid_astar test/test_hybrid_astar.cpp TIMEOUT 180)
  target_link_libraries(test_hybrid_astar ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(av_core)
ament_package()
