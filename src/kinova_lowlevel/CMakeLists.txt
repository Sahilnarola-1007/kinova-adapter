cmake_minimum_required(VERSION 3.16)
project(kinova_lowlevel LANGUAGES CXX)

# =============================================================================
# kinova_lowlevel — the 1 kHz control loop (Block A, Steps 1 and 2)
# =============================================================================
# This REPLACES the standalone non-ament CMake project of the same name.
#
# Why it moved into ros2_ws/src:
#   kinova_kinematics is an ament package exporting its targets through
#   ament_export_targets(). Consuming it from a plain CMake project outside the
#   workspace means hand-managing CMAKE_PREFIX_PATH, which breaks the
#   "clone and colcon build" property.
#
# rclcpp is used ONLY by step1_loop's force helper thread (ForceSubscriber).
# The control_cycle library and the ForceMailbox header stay ROS-free.
#
# Layout this file expects:
#   include/kinova_lowlevel/ControlCycle.hpp   
#   include/kinova_lowlevel/ActionSource.hpp
#   include/kinova_lowlevel/CsvLogger.hpp
#   include/kinova_lowlevel/MockSurface.hpp   <- spring surface + start pose (mock runs)
#   include/kinova_lowlevel/ForceMailbox.hpp  <- lock-free force hand-off (header-only)
#   include/kinova_lowlevel/ForceSubscriber.hpp
#   src/ForceSubscriber.cpp
#   src/ControlCycle.cpp                     
#   src/ActionSource.cpp
#   src/CsvLogger.cpp
#   src/step1_loop.cpp
#   tests/test_control_cycle.cpp
#   tests/test_cyclic_smoke.cpp
#   tests/test_contact_mock.cpp
#   tests/test_force_mailbox.cpp
#
# The existing hardware-only src/low_level_feedback_loop.cpp is NOT built here.
# It is the K-measurement rig and the evidence behind commanded-anchor
# integration; leave it where it is, untouched.
# =============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Every recorded timing number for this project is RelWithDebInfo. A Debug
# build is not comparable to any of them, so default to the one that is.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =============================================================================
# Build options
# =============================================================================
# Mirrors kinova_wrapper. MUST be passed identically to both packages:
#   colcon build --cmake-args -DUSE_KORTEX_MOCK=OFF
# kinova_wrapper propagates USE_KORTEX_MOCK as a PUBLIC compile definition, so a
# mismatch between the two packages is an ODR violation that would otherwise
# only show up as a confusing link error.
option(USE_KORTEX_MOCK "Build against mock Kortex SDK" ON)

# =============================================================================
# Dependencies
# =============================================================================
find_package(ament_cmake REQUIRED)
find_package(kinova_kinematics REQUIRED)   # computeFK, computeJacobian, solveDLS, SafetyFilter
find_package(kinova_wrapper REQUIRED)      # kortex_mock.hpp, or the real-SDK seam
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)              # step1_loop force helper thread only
find_package(geometry_msgs REQUIRED)       # WrenchStamped on /wrench_raw

# =============================================================================
# control_cycle — the per-cycle chain, and NOTHING else
# =============================================================================
# Deliberately knows nothing about Kortex, transports, timing, threads or files.
# Its interface is plain arrays and POD structs: measured joint positions in
# RADIANS in, commanded joint positions in RADIANS out.
#
# Why that boundary: it makes the whole control chain unit-testable with no SDK
# present at all — the mock is then only needed for the transport-level smoke
# test, not for testing the control logic. This is the piece an interviewer will
# actually read.
#
# Two static builds of the same sources. control_cycle stays non-PIC, so the
# benchmarked kinematics it links keeps its codegen. control_cycle_pic links the
# PIC kinematics instead, because a shared module (the Python binding) cannot
# absorb a non-PIC archive; nothing in this package links it.
foreach(_suffix "" "_pic")
  set(_target control_cycle${_suffix})
  add_library(${_target} STATIC
    src/ControlCycle.cpp
    src/ActionSource.cpp
    src/CsvLogger.cpp
    src/GravityCompensator.cpp
    src/PhaseDetector.cpp)

  target_include_directories(${_target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  target_link_libraries(${_target} PUBLIC
    kinova_kinematics::kinova_kinematics${_suffix}
    Eigen3::Eigen
  )
endforeach()
set_target_properties(control_cycle_pic PROPERTIES POSITION_INDEPENDENT_CODE ON)

# =============================================================================
# step1_loop — transport, pacing, logging
# =============================================================================
add_executable(step1_loop
  src/step1_loop.cpp
  src/CsvLogger.cpp
  src/ForceSubscriber.cpp
)

target_include_directories(step1_loop PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(step1_loop PRIVATE
  control_cycle
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  pthread
)

if(USE_KORTEX_MOCK)
  message(STATUS "kinova_lowlevel: building with MOCK Kortex SDK")

  # kortex_mock.hpp ships inside kinova_wrapper's exported include directory.
  target_link_libraries(step1_loop PRIVATE kinova_wrapper::kinova_wrapper)

  # kinova_wrapper already propagates this PUBLIC when IT was built with the
  # mock. Setting it again locally is deliberate: if the two packages were
  # configured inconsistently, this turns a silent wrong-headers compile into a
  # loud link failure.
  target_compile_definitions(step1_loop PRIVATE USE_KORTEX_MOCK)
else()
  # Kortex SDK location (override with -DKORTEX_DIR=/custom/path)
  if(DEFINED ENV{KORTEX_DIR})
    set(KORTEX_DIR "$ENV{KORTEX_DIR}" CACHE PATH "Path to Kortex C++ SDK")
  else()
    set(KORTEX_DIR "$ENV{HOME}/kinova_learning/kortex/api_cpp/examples/kortex_api"
        CACHE PATH "Path to Kortex C++ SDK")
  endif()

  message(STATUS "kinova_lowlevel: building with REAL Kortex SDK at ${KORTEX_DIR}")

  if(NOT EXISTS "${KORTEX_DIR}/lib/release/libKortexApiCpp.a")
    message(FATAL_ERROR "Kortex SDK not found at ${KORTEX_DIR}. "
                        "Install it or pass -DKORTEX_DIR=/correct/path")
  endif()

  target_include_directories(step1_loop SYSTEM PRIVATE
    ${KORTEX_DIR}/include
    ${KORTEX_DIR}/include/client
    ${KORTEX_DIR}/include/client_stubs
    ${KORTEX_DIR}/include/common
    ${KORTEX_DIR}/include/messages
    ${KORTEX_DIR}/include/google
  )

  # The SDK's OS detection fails on Ubuntu 24.04 / GCC 13 and emits
  # "#warning Unknown OS type!", after which it does not pull in the POSIX
  # socket headers. _OS_UNIX is what stops sockaddr_in being incomplete.
  target_compile_definitions(step1_loop PRIVATE _OS_UNIX)

  target_link_libraries(step1_loop PRIVATE
    ${KORTEX_DIR}/lib/release/libKortexApiCpp.a
  )
endif()

# =============================================================================
# Install
# =============================================================================
install(DIRECTORY include/ DESTINATION include)

install(
  TARGETS control_cycle control_cycle_pic
  EXPORT kinova_lowlevelTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(TARGETS step1_loop DESTINATION lib/${PROJECT_NAME})

ament_export_targets(kinova_lowlevelTargets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(kinova_kinematics Eigen3)

# =============================================================================
# Tests
# =============================================================================
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Control-chain tests: no SDK, no mock, no transport. Pure math in and out.
  ament_add_gtest(test_control_cycle tests/test_control_cycle.cpp)
  target_link_libraries(test_control_cycle control_cycle)

  # PI force regulator: header-only, no SDK, so it runs in both trees.
  ament_add_gtest(test_force_controller_pi tests/test_force_controller_pi.cpp)
  target_include_directories(test_force_controller_pi PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_features(test_force_controller_pi PUBLIC cxx_std_17)

  # Shared loop rules: header-only, no SDK, so it runs in both trees.
  ament_add_gtest(test_loop_rules tests/test_loop_rules.cpp)
  target_link_libraries(test_loop_rules control_cycle)

  # Tool-weight compensation: pure math, no SDK, so it runs in both trees.
  ament_add_gtest(test_gravity_compensator tests/test_gravity_compensator.cpp)
  target_link_libraries(test_gravity_compensator control_cycle)

  # Insertion phase detector: pure logic, no SDK, so it runs in both trees.
  ament_add_gtest(test_phase_detector tests/test_phase_detector.cpp)
  target_link_libraries(test_phase_detector control_cycle)

  # Force mailbox: header-only, no ROS, no SDK. With ENABLE_TSAN=ON only this
  # target is built with ThreadSanitizer. Use a separate build tree for it
  # (build_tsan/), never the mock or hardware tree.
  option(ENABLE_TSAN "Build test_force_mailbox with ThreadSanitizer" OFF)
  ament_add_gtest(test_force_mailbox tests/test_force_mailbox.cpp)
  target_include_directories(test_force_mailbox PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_force_mailbox pthread)
  if(ENABLE_TSAN)
    message(STATUS "kinova_lowlevel: test_force_mailbox built with ThreadSanitizer")
    target_compile_options(test_force_mailbox PRIVATE -fsanitize=thread -g -O1)
    target_link_options(test_force_mailbox PRIVATE -fsanitize=thread)
  endif()

  # Transport-level smoke test: needs the mock's BaseCyclic layer.
  # ArmState is a process-wide singleton, so every test in here must open with
  # a k_api::mock_control::ScopedReset guard.
  if(USE_KORTEX_MOCK)
    ament_add_gtest(test_cyclic_smoke tests/test_cyclic_smoke.cpp)
    target_link_libraries(test_cyclic_smoke
      control_cycle
      kinova_wrapper::kinova_wrapper
    )
    target_compile_definitions(test_cyclic_smoke PRIVATE USE_KORTEX_MOCK)

    # Closed-loop contact tests: the chain against the mock servo and a spring
    # surface. Same singleton rule as above; runContact() opens the guard.
    ament_add_gtest(test_contact_mock tests/test_contact_mock.cpp)
    target_link_libraries(test_contact_mock
      control_cycle
      kinova_wrapper::kinova_wrapper
    )
    target_compile_definitions(test_contact_mock PRIVATE USE_KORTEX_MOCK)
  endif()
endif()

ament_package()
