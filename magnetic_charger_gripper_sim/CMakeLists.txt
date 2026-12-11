cmake_minimum_required(VERSION 3.8)
project(magnetic_charger_gripper_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)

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

# The simulated board: protocol 2.1 on a pseudo-terminal, for the real driver.
add_executable(sim_charger_gripper_board src/sim_charger_gripper_board.cpp)
target_compile_features(sim_charger_gripper_board PRIVATE cxx_std_17)
target_include_directories(sim_charger_gripper_board PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(sim_charger_gripper_board rclcpp std_msgs px4_msgs)
target_link_libraries(sim_charger_gripper_board
  ${MCG_SIM_GZ_MSGS_TARGET}
  ${MCG_SIM_GZ_TRANSPORT_TARGET}
  util
)
install(TARGETS sim_charger_gripper_board DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories("include/${PROJECT_NAME}")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(magnetic_charger_gripper_sim_board_protocol_test test/board_protocol_test.cpp)
  if(TARGET magnetic_charger_gripper_sim_board_protocol_test)
    target_compile_features(magnetic_charger_gripper_sim_board_protocol_test PRIVATE cxx_std_17)
    target_include_directories(magnetic_charger_gripper_sim_board_protocol_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(magnetic_charger_gripper_sim_false_latch_fault_test test/false_latch_fault_test.cpp)
  if(TARGET magnetic_charger_gripper_sim_false_latch_fault_test)
    target_compile_features(magnetic_charger_gripper_sim_false_latch_fault_test PRIVATE cxx_std_17)
    target_include_directories(magnetic_charger_gripper_sim_false_latch_fault_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  # The board and the real driver against a fake Gazebo latch (gz-transport
  # only, no Gazebo server); the test's conftest takes a ROS domain of its own.
  ament_add_pytest_test(magnetic_charger_gripper_sim_board_test test/test_sim_board.py TIMEOUT 300)
endif()

ament_package()
