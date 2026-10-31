cmake_minimum_required(VERSION 3.16)
project(kinova_sim LANGUAGES CXX)

# =============================================================================
# kinova_sim — MuJoCo simulation of the Gen3
# =============================================================================
# Neither includes nor links kinova_wrapper or the Kortex SDK: the sim runner
# will call ControlCycle::step() directly, so nothing transport-shaped ever
# needs to be linked here. The tests depend on kinova_lowlevel only for the
# shared loop constants. USE_KORTEX_MOCK is not read in this file.
#
# For now this package only proves the toolchain: it finds MuJoCo, loads the
# unmodified Menagerie model, and steps it. The model edits (joint ranges,
# ctrlrange removal) and the insertion scene are recorded in models/gen3/PROVENANCE.md.
# =============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Every recorded timing number for this project is RelWithDebInfo; a Debug
# build is not comparable to any of them. Same default as kinova_lowlevel.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)   # sim_smoke resolves its own share dir

# =============================================================================
# MuJoCo
# =============================================================================
# Not a CMake package here — this is the upstream tarball layout (include/, lib/),
# so it is located by path and wrapped in an imported target by hand.
set(MUJOCO_DIR "$ENV{HOME}/.mujoco/mujoco-3.15.0"
    CACHE PATH "Root of the MuJoCo C++ distribution (include/, lib/)")

# The pinned version. Physics results are only comparable across identical
# MuJoCo versions, so a different one is a configure error, not a warning:
# finding out from a silently different contact solver is far more expensive.
set(MUJOCO_REQUIRED_VERSION "3.15.0")

set(MUJOCO_INCLUDE_DIR "${MUJOCO_DIR}/include")
set(MUJOCO_LIBRARY "${MUJOCO_DIR}/lib/libmujoco.so")
set(MUJOCO_VERSION_HEADER "${MUJOCO_INCLUDE_DIR}/mujoco/mujoco.h")

if(NOT EXISTS "${MUJOCO_LIBRARY}")
  message(FATAL_ERROR
    "MuJoCo library not found at ${MUJOCO_LIBRARY}. "
    "Install MuJoCo ${MUJOCO_REQUIRED_VERSION} or pass -DMUJOCO_DIR=/correct/path")
endif()
if(NOT EXISTS "${MUJOCO_VERSION_HEADER}")
  message(FATAL_ERROR
    "MuJoCo headers not found at ${MUJOCO_VERSION_HEADER}. "
    "Expected the upstream layout ${MUJOCO_DIR}/{include,lib}")
endif()

# mujoco.h carries the header version as a single integer:
#   mjVERSION_HEADER = major*1000000 + minor*1000 + patch
# Read it rather than trusting the directory name, which anyone can rename.
file(STRINGS "${MUJOCO_VERSION_HEADER}" _mujoco_version_line
     REGEX "^#define[ \t]+mjVERSION_HEADER[ \t]+[0-9]+")
if(NOT _mujoco_version_line)
  message(FATAL_ERROR
    "Could not read mjVERSION_HEADER from ${MUJOCO_VERSION_HEADER}.")
endif()
string(REGEX REPLACE "^#define[ \t]+mjVERSION_HEADER[ \t]+([0-9]+).*" "\\1"
       MUJOCO_VERSION_INT "${_mujoco_version_line}")

# Same arithmetic, so the required version is written once, in dotted form.
string(REPLACE "." ";" _required_parts "${MUJOCO_REQUIRED_VERSION}")
list(GET _required_parts 0 _req_major)
list(GET _required_parts 1 _req_minor)
list(GET _required_parts 2 _req_patch)
math(EXPR MUJOCO_REQUIRED_VERSION_INT
     "${_req_major} * 1000000 + ${_req_minor} * 1000 + ${_req_patch}")

if(NOT MUJOCO_VERSION_INT EQUAL MUJOCO_REQUIRED_VERSION_INT)
  message(FATAL_ERROR
    "MuJoCo version mismatch at ${MUJOCO_DIR}: headers report "
    "mjVERSION_HEADER=${MUJOCO_VERSION_INT}, this package requires "
    "${MUJOCO_REQUIRED_VERSION} (${MUJOCO_REQUIRED_VERSION_INT}). "
    "The version is pinned because contact and solver behaviour is not "
    "comparable across versions.")
endif()

message(STATUS "kinova_sim: MuJoCo ${MUJOCO_REQUIRED_VERSION} at ${MUJOCO_DIR}")

add_library(mujoco::mujoco SHARED IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")

# =============================================================================
# Model location
# =============================================================================
# The models are plain data files loaded by path at runtime, and the two
# consumers want different copies of them. The TESTS read the source tree, via
# the compile definition below, so `colcon test` never depends on the install
# step having run. sim_smoke reads the INSTALLED copy through ament_index_cpp,
# so what it exercises is what a consumer outside the workspace would get.
#
# Either way the path must be absolute: given a relative one, MuJoCo resolves a
# nested <include> against a doubled directory and the load fails.
set(KINOVA_SIM_MODELS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/models")

install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models)

# =============================================================================
# Headers
# =============================================================================
# Header-only so far: SensorToTool.hpp is the ft_site -> f_tool map, used by the
# tests now and by the sim backend next. Installed and exported so it stays usable from outside
# this package without becoming a second copy of itself.
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)

# =============================================================================
# sim_smoke — toolchain proof: load the model, step it, exit 0
# =============================================================================
add_executable(sim_smoke src/sim_smoke.cpp)
target_link_libraries(sim_smoke PRIVATE mujoco::mujoco ament_index_cpp::ament_index_cpp)
# libmujoco.so lives outside the loader's default search path, so carry its
# directory in the RPATH instead of asking anyone to set LD_LIBRARY_PATH.
set_target_properties(sim_smoke PROPERTIES
  BUILD_RPATH "${MUJOCO_DIR}/lib"
  INSTALL_RPATH "${MUJOCO_DIR}/lib")

install(TARGETS sim_smoke DESTINATION lib/${PROJECT_NAME})

# =============================================================================
# Tests
# =============================================================================
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # kinova_kinematics is the single source of the SafetyBounds joint limits the
  # range guard compares against — Eigen only, no ROS, no Kortex, no mock flag,
  # so the kinova_wrapper/Kortex ban is untouched. Test-only: sim_smoke does not
  # link it.
  find_package(kinova_kinematics REQUIRED)

  # kinova_lowlevel for kDtS, the loop period the scene timestep must equal.
  # Its exported control_cycle target carries no kinova_wrapper or Kortex link.
  find_package(kinova_lowlevel REQUIRED)

  # Structural guards on the model: the joint 2/4/6 ranges stay wider than the
  # SafetyBounds limits, joints 1/3/5/7 stay unlimited, no actuator clamps the
  # position command, and the scene steps at the control-loop period.
  ament_add_gtest(test_model_loads tests/test_model_loads.cpp)
  target_link_libraries(test_model_loads
    mujoco::mujoco
    kinova_kinematics::kinova_kinematics
    kinova_lowlevel::control_cycle)
  target_compile_definitions(test_model_loads PRIVATE
    KINOVA_SIM_MODELS_DIR="${KINOVA_SIM_MODELS_DIR}")
  set_target_properties(test_model_loads PROPERTIES
    BUILD_RPATH "${MUJOCO_DIR}/lib")

  # The MuJoCo pinch_site pose against computeFK over six pose groups.
  # Needs kinova_kinematics for both computeFK and the SafetyBounds limits the
  # random and near-limit groups sample from.
  ament_add_gtest(test_fk_agreement tests/test_fk_agreement.cpp)
  target_link_libraries(test_fk_agreement
    mujoco::mujoco
    kinova_kinematics::kinova_kinematics)
  target_compile_definitions(test_fk_agreement PRIVATE
    KINOVA_SIM_MODELS_DIR="${KINOVA_SIM_MODELS_DIR}")
  set_target_properties(test_fk_agreement PROPERTIES
    BUILD_RPATH "${MUJOCO_DIR}/lib")

  # The ft_site -> f_tool map. Needs kinova_kinematics for the FK rotation that
  # turns a tool-frame pull direction into the world frame xfrc_applied wants.
  ament_add_gtest(test_ft_sign tests/test_ft_sign.cpp)
  target_include_directories(test_ft_sign PRIVATE include)
  target_link_libraries(test_ft_sign
    mujoco::mujoco
    kinova_kinematics::kinova_kinematics)
  target_compile_definitions(test_ft_sign PRIVATE
    KINOVA_SIM_MODELS_DIR="${KINOVA_SIM_MODELS_DIR}")
  set_target_properties(test_ft_sign PROPERTIES
    BUILD_RPATH "${MUJOCO_DIR}/lib")
endif()

ament_package()
