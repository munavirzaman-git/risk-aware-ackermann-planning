cmake_minimum_required(VERSION 3.8)
project(av_simulation)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch worlds config rviz scenarios road_scenarios traffic_scenarios textures DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/circle_test.py scripts/state_estimation_test.py
  scripts/steering_step_test.py
  scripts/actuator_id_test.py scripts/road_run_monitor.py
  scripts/run_phase5_validation.sh
  scripts/run_phase6_validation.sh
  scripts/run_phase8_validation.sh
  scripts/run_phase9_validation.sh
  scripts/run_phase9_faults.sh scripts/fault_injector.py
  scripts/global_path_follower.py scripts/carla_bridge.py
  scripts/run_phase7_validation.sh DESTINATION lib/${PROJECT_NAME})
ament_package()
