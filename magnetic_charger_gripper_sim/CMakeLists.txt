cmake_minimum_required(VERSION 3.8)
project(magnetic_charger_gripper_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(magnetic_charger_gripper_interfaces REQUIRED)

# Gazebo Harmonic (gz-transport13, gz-msgs10), else Garden.
find_package(gz-transport13 QUIET)
if(gz-transport13_FOUND)
  find_package(gz-msgs10 REQUIRED)
  set(MCG_SIM_GZ_MSGS_TARGET gz-msgs10::core)
  set(MCG_SIM_GZ_TRANSPORT_TARGET gz-transport13::core)
else()
  find_package(gz-transport12 REQUIRED)
  find_package(gz-msgs9 REQUIRED)
  set(MCG_SIM_GZ_MSGS_TARGET gz-msgs9::core)
  set(MCG_SIM_GZ_TRANSPORT_TARGET gz-transport12::core)
endif()

add_executable(sim_charger_gripper_node src/sim_charger_gripper_node.cpp)
target_compile_features(sim_charger_gripper_node PRIVATE cxx_std_17)
target_include_directories(sim_charger_gripper_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(sim_charger_gripper_node
  rclcpp
  rclcpp_lifecycle
  std_msgs
  px4_msgs
  pluginlib
  magnetic_charger_gripper_interfaces
)
target_link_libraries(sim_charger_gripper_node
  ${MCG_SIM_GZ_MSGS_TARGET}
  ${MCG_SIM_GZ_TRANSPORT_TARGET}
)
install(TARGETS sim_charger_gripper_node DESTINATION lib/${PROJECT_NAME})

# The headers (the bench interlock plugin base class, the OPEN gate and the
# false-latch fault) for interlock plugins and tests.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_dependencies(rclcpp_lifecycle pluginlib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(magnetic_charger_gripper_sim_gripper_safety_test test/gripper_safety_test.cpp)
  if(TARGET magnetic_charger_gripper_sim_gripper_safety_test)
    target_compile_features(magnetic_charger_gripper_sim_gripper_safety_test PRIVATE cxx_std_17)
    target_include_directories(magnetic_charger_gripper_sim_gripper_safety_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(magnetic_charger_gripper_sim_false_latch_fault_test test/false_latch_fault_test.cpp)
  if(TARGET magnetic_charger_gripper_sim_false_latch_fault_test)
    target_compile_features(magnetic_charger_gripper_sim_false_latch_fault_test PRIVATE cxx_std_17)
    target_include_directories(magnetic_charger_gripper_sim_false_latch_fault_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_pytest_test(magnetic_charger_gripper_sim_node_source_test test/test_node_source.py)

  # The node tests take a ROS domain of their own (test/conftest.py).
  ament_add_pytest_test(magnetic_charger_gripper_sim_rates_test test/test_sim_charger_gripper_rates.py)

  # The node against a fake Gazebo latch (gz-transport only, no Gazebo
  # server): lifecycle cycles and restarts never command OPEN, the OPEN gate,
  # the commanded state and the bench interlock.
  ament_add_pytest_test(magnetic_charger_gripper_sim_safety_test
    test/test_sim_charger_gripper_safety.py
    TIMEOUT 240
  )
endif()

ament_package()
