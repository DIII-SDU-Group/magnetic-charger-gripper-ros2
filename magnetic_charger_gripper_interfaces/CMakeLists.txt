cmake_minimum_required(VERSION 3.8)
project(magnetic_charger_gripper_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

set(msgs
  msg/BoardLinkStatus.msg
  msg/BoardStatus.msg
  msg/ChargerOperatingMode.msg
  msg/ChargerStatus.msg
  msg/GripperCommandState.msg
  msg/GripperStatus.msg
)

set(srvs
  srv/GripperBenchOpen.srv
  srv/GripperCommand.srv
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msgs}
  ${srvs}
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(magnetic_charger_gripper_interfaces_manifest_test
    test/test_interface_manifest.py
  )
endif()

ament_package()
