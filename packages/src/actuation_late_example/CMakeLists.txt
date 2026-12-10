# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

cmake_minimum_required(VERSION 3.8)
project(actuation_late_example)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# Spelled out per executable: colcon lf-analyze maps each node's executable to
# its source through these add_executable lines.
add_executable(actuation_node src/actuation_node.cpp)
target_include_directories(actuation_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(actuation_node rclcpp std_msgs)

add_executable(sink_node src/sink_node.cpp)
target_include_directories(sink_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sink_node rclcpp std_msgs)

# A reaction subscribed to /rosout: it shows that the output-deadline
# diagnostics never reach /rosout and never run a reaction.
add_executable(rosout_watch_node src/rosout_watch_node.cpp)
target_include_directories(rosout_watch_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rosout_watch_node rclcpp rcl_interfaces)

install(TARGETS
  actuation_node
  sink_node
  rosout_watch_node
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
ament_export_dependencies(rclcpp std_msgs rcl_interfaces)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  # The generated systems of launch/{bound,off,tiny} against late tags
  # derived by hand, and their outputs against each other. Skips unless
  # the three lf_generated_actuation_late_example_* packages are installed
  # (colcon lf --package actuation_late_example --timeout "2 sec"), fails
  # instead under ACTUATION_LATE_NO_SKIP=1.
  ament_add_pytest_test(actuation_late_system test/test_actuation_late_system.py TIMEOUT 240)
  # RCLLF_PLANT_RECORD publish, actuation_late and lf_stop
  # entries of the bound system (reader: stamped_input_example/test).
  ament_add_pytest_test(plant_record_actuation test/test_plant_record_actuation.py TIMEOUT 120)
endif()

ament_package()
