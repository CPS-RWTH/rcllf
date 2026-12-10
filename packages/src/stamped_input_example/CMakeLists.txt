# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

cmake_minimum_required(VERSION 3.8)
project(stamped_input_example)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(stamped_input_node src/stamped_input_node.cpp)
target_include_directories(stamped_input_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(stamped_input_node rclcpp geometry_msgs)

# The stamped input plus an output with a deadline, for record and replay.
add_executable(stamped_echo_node src/stamped_echo_node.cpp)
target_include_directories(stamped_echo_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(stamped_echo_node rclcpp geometry_msgs std_msgs)

install(TARGETS
  stamped_input_node
  stamped_echo_node
  DESTINATION lib/${PROJECT_NAME}
)


install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Export headers so downstream lf_generated_* packages can include them.
ament_export_include_directories(include)
ament_export_dependencies(rclcpp geometry_msgs std_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  # The generated bringup system against tags derived by hand. Skips unless
  # lf_generated_stamped_input_example_bringup is installed (colcon lf
  # --package stamped_input_example --timeout "6 sec"), fails instead under
  # STAMPED_INPUT_NO_SKIP=1.
  ament_add_pytest_test(stamp_anchor_system test/test_stamp_anchor_system.py TIMEOUT 120)
  # RCLLF_PLANT_RECORD on the same feed (timeout and request_stop runs), read
  # by test/plant_record_reader.py.
  ament_add_pytest_test(plant_record_system test/test_plant_record_system.py TIMEOUT 200)
  # The same checks on recordings of real runs (always runs).
  ament_add_pytest_test(plant_record_fixtures test/test_plant_record_fixtures.py TIMEOUT 60)
  # A live run of the replay launch, recorded and replayed with
  # RCLLF_PLANT_REPLAY, gives the same admitted tags, order, values,
  # publications and stop tag (timeout and request_stop runs). Skips unless
  # lf_generated_stamped_input_example_replay is installed.
  ament_add_pytest_test(plant_replay_system test/test_plant_replay_system.py TIMEOUT 400)
endif()

ament_package()
