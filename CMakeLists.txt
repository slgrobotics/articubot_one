cmake_minimum_required(VERSION 3.15)
project(articubot_one)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install Python package (articubot_one/) - "helpers" includes
ament_python_install_package(${PROJECT_NAME})

# Install all directories recursively
install(
  DIRECTORY assets config description docs launch robots
  DESTINATION share/${PROJECT_NAME}
)

# Provide resource index for python package - "helpers" includes
install(
  FILES resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages
)

install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

# Run the F9P preparation script alongside its UBX helper.
install(FILES
  scripts/u-blox/dragger_f9p_prepare.py
  scripts/u-blox/dragger_usb_serial.py
  DESTINATION share/${PROJECT_NAME}/scripts/u-blox
)

# Install robot utilities
install(PROGRAMS
  scripts/run_battery_state_compat.py
  scripts/run_dragger_rtk_heading.py
  scripts/patrol_rotate_at_stop.py
  scripts/patrol_wait_at_stop.py
  scripts/patrol_say_at_stop.py
  scripts/patrol_arm_operation.py
  scripts/mcp_yaml_generator.sh
  scripts/gps_waypoint_follower.py
  scripts/xy_waypoint_follower.py
  scripts/seggy_docking_endurance.sh
  scripts/seggy_firmware_square.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(docking_launch_test test/test_docking_launch.py)
  ament_add_pytest_test(battery_state_compat_test test/test_battery_state_compat.py)
  ament_add_pytest_test(dragger_rtk_heading_test test/test_dragger_rtk_heading.py)
  ament_add_pytest_test(map_orientation_launch_test test/test_map_orientation_launch.py)
  ament_add_pytest_test(wifi_survey_v2_launch_test test/test_wifi_survey_v2_launch.py)
endif()

ament_package()
