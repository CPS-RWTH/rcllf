# Copyright 2026 rcllf Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.8)
project(rcllf_binding)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl REQUIRED)
find_package(tracetools REQUIRED)
find_package(composition_interfaces REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rcllf_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_lifecycle REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(type_description_interfaces REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)

# --- reactor-c as a static library ---
set(REACTOR_C_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../third_party/reactor-c)

set(LF_SINGLE_THREADED 1)
set(LOG_LEVEL 2)  # LOG_LEVEL_INFO
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include_directories(${REACTOR_C_DIR}/include)
include_directories(${REACTOR_C_DIR}/include/api)
include_directories(${REACTOR_C_DIR}/include/core)
include_directories(${REACTOR_C_DIR}/include/core/federated)
include_directories(${REACTOR_C_DIR}/include/core/modal_models)
include_directories(${REACTOR_C_DIR}/include/core/platform)
include_directories(${REACTOR_C_DIR}/include/core/threaded)
include_directories(${REACTOR_C_DIR}/include/core/utils)

add_subdirectory(${REACTOR_C_DIR} ${CMAKE_CURRENT_BINARY_DIR}/reactor-c)

# reactor-c's CMakeLists unconditionally includes test/Tests.cmake (no
# BUILD_TESTING guard upstream), which registers its own test executables
# with per-target -Werror. Those test sources rely on assert() to "use"
# their variables, so any -DNDEBUG build (Release/RelWithDebInfo) strips the
# asserts and aborts the whole build on -Werror=unused-variable. We never run
# reactor-c's suite from this package: exclude its test targets from the
# default build and disable their ctest registrations so `colcon test` is
# unaffected.
get_property(_reactor_c_targets DIRECTORY ${REACTOR_C_DIR} PROPERTY BUILDSYSTEM_TARGETS)
foreach(_target IN LISTS _reactor_c_targets)
  if(_target MATCHES "_test_c$")
    set_target_properties(${_target} PROPERTIES EXCLUDE_FROM_ALL TRUE)
  endif()
endforeach()
get_property(_reactor_c_tests DIRECTORY ${REACTOR_C_DIR} PROPERTY TESTS)
foreach(_test IN LISTS _reactor_c_tests)
  set_property(TEST ${_test} DIRECTORY ${REACTOR_C_DIR} PROPERTY DISABLED TRUE)
endforeach()

# The platform clock (lf_unix_clock_support.c) logs through
# reactor-c's util.c, but upstream never declares that edge, so the linker
# scans libreactor-c.a once, before the platform archive. Debug builds hide
# this: tag.c's LF_ASSERTN pulls util.c.o in early, and NDEBUG compiles that
# reference out. Without the edge a Release librcllf_binding.so lacks util.c.o
# and every executable linking it pulls util.c.o itself, which needs the
# lfc-generated _lf_get_environments. Declaring the cycle makes CMake repeat
# libreactor-c.a after the platform archive.
cmake_policy(SET CMP0079 NEW)
target_link_libraries(lf-low-level-platform-impl PRIVATE reactor-c)

# --- rcllf_binding shared library ---
add_library(rcllf_binding SHARED
  src/rid_table.cpp
  src/time_source.cpp
  src/clock_guard.cpp
  src/clock_publisher.cpp
  src/runtime.cpp
  src/reaction_shutdown.cpp
  src/node_binding.cpp
  src/bind_check.cpp
  src/service_pairing.cpp
  src/reaction_dispatch.cpp
  src/action_channels.cpp
  src/action_client_guard.cpp
  src/take_mode.cpp
  src/legacy_env.cpp
  src/match_warmup.cpp
  src/pair_match.cpp
  src/tag_log.cpp
  src/xtag_link.cpp
  src/policy_table.cpp
  src/node_registry.cpp
  src/thread_role.cpp
  src/ingress.cpp
  src/external_input.cpp
  src/output_deadline.cpp
  src/plant_record.cpp
  src/plant_replay.cpp
  src/correspondence.cpp
  src/correspondence_join.cpp
  src/corr_runtime.cpp
  src/corr_runtime_api.cpp
  src/corr_runtime_epoch.cpp
  src/corr_test_hooks.cpp
  src/corr_runtime_xfed.cpp
  src/semantic_trace.cpp
  src/handle_matching.cpp
  src/input_period.cpp
  src/silence_deadline.cpp
  src/bna_runtime.cpp
  src/tf2_ingress.cpp
  src/tf2_runtime.cpp
  src/lifecycle_gate.cpp
  src/readback.cpp
)

# The `rcllf` LTTng UST provider. Optional at build: without
# lttng-ust the emit layer compiles to a no-op sink and no marker is installed.
option(RCLLF_TRACE_PROVIDER "Build the rcllf LTTng UST provider when lttng-ust is found" ON)
set(RCLLF_HAVE_LTTNG FALSE)
if(RCLLF_TRACE_PROVIDER)
  find_package(PkgConfig QUIET)
  if(PKG_CONFIG_FOUND)
    pkg_check_modules(LTTNG_UST QUIET lttng-ust)
  endif()
  if(LTTNG_UST_FOUND)
    set(RCLLF_HAVE_LTTNG TRUE)
  else()
    message(WARNING "rcllf trace provider disabled: lttng-ust not found")
  endif()
endif()
ament_package_xml()
target_compile_definitions(rcllf_binding PRIVATE
  RCLLF_BINDING_VERSION="${rcllf_binding_VERSION}")
# Fault-injection test hooks (src/corr_test_hooks.cpp) exist only in builds
# that ask for them. Measurement builds keep the default OFF and contain no
# hook code. The older hooks RCLLF_TEST_CORR_DROP_TOKEN / _DROP_SAMPLE /
# _DRAIN_DELAY are gated too.
option(RCLLF_CORR_TEST_HOOKS "Compile correspondence fault-injection test hooks" OFF)
if(RCLLF_CORR_TEST_HOOKS)
  message(WARNING "rcllf_binding: RCLLF_CORR_TEST_HOOKS=ON, fault-injection hooks compiled in")
  target_compile_definitions(rcllf_binding PRIVATE RCLLF_CORR_TEST_HOOKS=1)
endif()
if(RCLLF_HAVE_LTTNG)
  target_sources(rcllf_binding PRIVATE src/rcllf_tp.c src/rcllf_stop_tp.c)
  target_compile_definitions(rcllf_binding PRIVATE RCLLF_HAVE_LTTNG=1)
  target_include_directories(rcllf_binding PRIVATE ${LTTNG_UST_INCLUDE_DIRS})
  target_link_libraries(rcllf_binding ${LTTNG_UST_LIBRARIES})
endif()

target_include_directories(rcllf_binding PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(rcllf_binding PRIVATE
  src/
  ${REACTOR_C_DIR}/include
  ${REACTOR_C_DIR}/include/api
  ${REACTOR_C_DIR}/include/core
  ${REACTOR_C_DIR}/include/core/utils
)

# _lf_get_environments is generated by lfc into the final binary that links
# rcllf_binding; allow it to be unresolved in the shared library itself.
target_link_options(rcllf_binding PRIVATE -Wl,--allow-shlib-undefined)
target_link_libraries(rcllf_binding reactor-c lib ${CMAKE_DL_LIBS})
ament_target_dependencies(rcllf_binding
  rclcpp
  rclcpp_action
  rclcpp_components
  rcl
  rcl_lifecycle
  composition_interfaces
  nlohmann_json
  rosgraph_msgs
  rcllf_msgs
  lifecycle_msgs
  rcl_interfaces
  type_description_interfaces
  rosidl_typesupport_introspection_cpp
)

# --- Install ---
install(TARGETS rcllf_binding
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# The generator copies this marker into the static trace manifest.
if(RCLLF_HAVE_LTTNG)
  file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/trace_provider
    "rcllf ${LTTNG_UST_VERSION}\n")
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/trace_provider
    DESTINATION share/${PROJECT_NAME}
  )
endif()

# The publication gate is compiled into every generated executable
# (its rcl_* definitions must live in the executable to preempt librcl).
# The clock gate is compiled in next to it (its
# rclcpp::Clock definitions must live in the executable to preempt librclcpp).
install(FILES src/publication_gate.cpp src/clock_gate.cpp src/action_gate.cpp
  DESTINATION share/${PROJECT_NAME}/src
)


# Optional diagnostic: an LD_PRELOAD probe that traces when DDS matches each
# reader (see README.md, "Optional diagnostics"). Needs lttng-ust for its
# `rcllf_dds` provider.
if(RCLLF_HAVE_LTTNG)
  add_library(rcllf_match_probe SHARED src/match_probe_preload.cpp)
  ament_target_dependencies(rcllf_match_probe rcl)
  target_include_directories(rcllf_match_probe PRIVATE src/ ${LTTNG_UST_INCLUDE_DIRS})
  target_link_libraries(rcllf_match_probe ${LTTNG_UST_LIBRARIES} ${CMAKE_DL_LIBS})
  install(TARGETS rcllf_match_probe
    LIBRARY DESTINATION lib
  )
endif()

# --- Export for downstream packages (lfc-generated) ---
ament_export_include_directories(include)
ament_export_libraries(rcllf_binding)
ament_export_dependencies(
  rclcpp rclcpp_action rclcpp_components rcl composition_interfaces rosgraph_msgs rcllf_msgs
  lifecycle_msgs rcl_interfaces type_description_interfaces)

if(BUILD_TESTING)
  include(test/CMakeLists.txt)
endif()

ament_package()
