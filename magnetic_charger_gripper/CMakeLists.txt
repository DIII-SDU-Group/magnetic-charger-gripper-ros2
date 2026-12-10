cmake_minimum_required(VERSION 3.8)
project(magnetic_charger_gripper)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/charger_gripper_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(magnetic_charger_gripper_protocol_test
    test/test_protocol.py
  )
  ament_add_pytest_test(magnetic_charger_gripper_gripper_safety_test
    test/test_gripper_safety.py
  )
  ament_add_pytest_test(magnetic_charger_gripper_bench_interlock_test
    test/test_bench_interlock.py
  )
  ament_add_pytest_test(magnetic_charger_gripper_board_parameters_test
    test/test_board_parameters.py
  )
  ament_add_pytest_test(magnetic_charger_gripper_testing_helpers_test
    test/test_testing_helpers.py
  )
  # The node against a fake board on a pseudo-terminal: lifecycle cycles,
  # kills and respawns, the OPEN gate and the bench override. The test's
  # conftest takes a ROS domain of its own.
  ament_add_pytest_test(magnetic_charger_gripper_node_integration_test
    test/test_node_integration.py
    TIMEOUT 300
  )
endif()

ament_package()
