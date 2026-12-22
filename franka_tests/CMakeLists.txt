cmake_minimum_required(VERSION 3.8)
project(franka_tests)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(Franka REQUIRED)
  find_package(franka_hardware REQUIRED)
  find_package(franka_msgs REQUIRED)
  find_package(hardware_interface REQUIRED)
  find_package(pluginlib REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(std_srvs REQUIRED)

  # The driver of the real robot, compiled against fake_robot/include/franka_hardware/real/robot.hpp
  # instead of the original robot.hpp. Everything except the connection to the robot is the original code.
  set(DRIVER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../franka_hardware)
  add_library(fake_robot_hardware SHARED
    fake_robot/src/robot.cpp
    ${DRIVER_DIR}/src/real/franka_multi_hardware_interface.cpp
    ${DRIVER_DIR}/src/real/franka_param_service_server.cpp
    ${DRIVER_DIR}/src/real/franka_error_recovery_service_server.cpp
    ${DRIVER_DIR}/src/common/franka_executor.cpp
    ${DRIVER_DIR}/src/common/control_mode.cpp
    ${DRIVER_DIR}/src/common/helper_functions.cpp)
  # The fake robot.hpp has to be found before the original one
  target_include_directories(fake_robot_hardware BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/fake_robot/include
    ${DRIVER_DIR}/include)
  ament_target_dependencies(fake_robot_hardware
    Franka franka_msgs hardware_interface pluginlib rclcpp rclcpp_lifecycle std_srvs)
  target_link_libraries(fake_robot_hardware Eigen3::Eigen)
  # Never use the classes of the same name from libfranka_hardware.so
  target_link_options(fake_robot_hardware PRIVATE -Wl,-Bsymbolic)

  pluginlib_export_plugin_description_file(hardware_interface fake_robot_hardware.xml)
  install(TARGETS fake_robot_hardware DESTINATION lib)

  ament_add_pytest_test(launch_files test/test_launch_files.py TIMEOUT 800)
  ament_add_pytest_test(single_arm test/test_single_arm.py TIMEOUT 500)
  ament_add_pytest_test(dual_arm test/test_dual_arm.py TIMEOUT 500)
  ament_add_pytest_test(driver test/test_driver.py TIMEOUT 300)
  ament_add_pytest_test(multi_mode test/test_multi_mode.py TIMEOUT 300)

  # The simulation is optional, see BUILD_SIM of franka_hardware
  find_package(mujoco_ros_control QUIET)
  if(mujoco_ros_control_FOUND)
    ament_add_pytest_test(simulation test/test_simulation.py TIMEOUT 600)
    ament_add_pytest_test(simulation_scenarios test/test_simulation_scenarios.py TIMEOUT 600)
  endif()
endif()

ament_package()
