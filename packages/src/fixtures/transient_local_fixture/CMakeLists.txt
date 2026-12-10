# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

cmake_minimum_required(VERSION 3.8)
project(transient_local_fixture)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# One executable per node class. Spelled out:
# the analyzer resolves executables from literal add_executable calls.
add_executable(tl_latch_pub src/tl_latch_pub.cpp)
ament_target_dependencies(tl_latch_pub rclcpp std_msgs)

add_executable(tl_latch_pub_deep src/tl_latch_pub_deep.cpp)
ament_target_dependencies(tl_latch_pub_deep rclcpp std_msgs)

add_executable(tl_latch_sub src/tl_latch_sub.cpp)
ament_target_dependencies(tl_latch_sub rclcpp std_msgs)

install(TARGETS
  tl_latch_pub
  tl_latch_pub_deep
  tl_latch_sub
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
