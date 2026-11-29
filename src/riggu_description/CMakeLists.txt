cmake_minimum_required(VERSION 3.8)
project(riggu_description NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# riggu_description.robot: robot.yaml loader and footprint, shared by launch files
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch rviz urdf
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_urdf test/test_urdf.py TIMEOUT 120)
  ament_add_pytest_test(test_robot_module test/test_robot_module.py)
endif()

ament_package()
