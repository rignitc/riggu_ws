cmake_minimum_required(VERSION 3.8)
project(riggu_gazebo NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz worlds
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Headless Gazebo smoke test: skipped unless RIGGU_SIM_TEST=1 (CI runs it as its own step).
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_sim_smoke.py TIMEOUT 420
    ENV ROS_DOMAIN_ID=88 GZ_PARTITION=riggu_sim_smoke)
endif()

ament_package()
