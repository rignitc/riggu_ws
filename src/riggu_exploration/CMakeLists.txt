cmake_minimum_required(VERSION 3.8)
project(riggu_exploration)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# Frontier search, wavefront and scoring: no ROS, unit-tested on synthetic grids.
add_library(frontier_core STATIC src/frontier.cpp)
target_include_directories(frontier_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(frontier_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(explorer src/explorer_node.cpp)
target_link_libraries(explorer frontier_core yaml-cpp)
ament_target_dependencies(explorer
  controller_manager_msgs geometry_msgs nav2_msgs nav_msgs rclcpp rclcpp_action sensor_msgs
  slam_toolbox std_msgs std_srvs tf2 tf2_ros visualization_msgs)

install(TARGETS explorer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frontier test/test_frontier.cpp)
  target_link_libraries(test_frontier frontier_core)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_exploration_config test/test_exploration_config.py)

  # mock bring-up + Nav2 with SLAM + a raycast /scan on the house map: the explorer maps
  # the spawn room (bounds polygon), returns and saves. Own ROS_DOMAIN_ID (see riggu_bringup).
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_explore_mock.py TIMEOUT 600 ENV ROS_DOMAIN_ID=91)
endif()

ament_package()
