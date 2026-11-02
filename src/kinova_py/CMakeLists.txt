cmake_minimum_required(VERSION 3.16)
project(kinova_py LANGUAGES CXX)

# =============================================================================
# kinova_py — the C++ control chain as a Python module
# =============================================================================
# Python drives the chain; the chain itself stays the compiled C++ that also
# runs on the arm. A Python extension is a shared object, so it links the
# position-independent builds (kinova_kinematics_pic, control_cycle_pic), never
# the non-PIC originals the benchmarks measure.
#
# kinova_sim is used only for the header-only SensorToTool.hpp.
#
# pybind11 comes from the Python virtual environment, not from the system or
# ROS packages, because NumPy 2 support starts at pybind11 2.12 and the system
# copy is older. requirements.txt pins the versions; README.md has the setup.
# =============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Same default as kinova_lowlevel: every recorded timing number is RelWithDebInfo.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =============================================================================
# Python and pybind11, both from the virtual environment
# =============================================================================
# Two interpreters, deliberately, under two CMake prefixes. ament's own tooling
# runs on the system python3 (Python3_*), because it needs catkin_pkg, which
# the venv does not carry. The module is built for the venv interpreter
# (Python_*): that one interpreter decides the headers it is compiled against
# and the pybind11 that is found. pybind11 prefers Python_ when both are found.
# The venv is created from the same system python3, so the ABI is the same.
# Override with -DPython_EXECUTABLE / -Dpybind11_DIR.
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)   # PYTHON_INSTALL_DIR
find_package(kinova_kinematics REQUIRED)
find_package(kinova_lowlevel REQUIRED)
find_package(kinova_sim REQUIRED)
find_package(Eigen3 REQUIRED)

set(Python_EXECUTABLE "$ENV{HOME}/venvs/kinova_sim/bin/python3"
    CACHE FILEPATH "Python interpreter the module is built for (the venv's)")
if(NOT EXISTS "${Python_EXECUTABLE}")
  message(FATAL_ERROR
    "Python interpreter not found at ${Python_EXECUTABLE}. Create the venv as "
    "described in README.md or pass -DPython_EXECUTABLE=/path/to/python3")
endif()
find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)

if(NOT pybind11_DIR)
  execute_process(
    COMMAND "${Python_EXECUTABLE}" -m pybind11 --cmakedir
    OUTPUT_VARIABLE _pybind11_cmakedir
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _pybind11_result)
  if(NOT _pybind11_result EQUAL 0)
    message(FATAL_ERROR
      "pybind11 is not installed for ${Python_EXECUTABLE}. "
      "Install requirements.txt into that environment (see README.md).")
  endif()
  set(pybind11_DIR "${_pybind11_cmakedir}" CACHE PATH "pybind11 CMake config directory")
endif()

find_package(pybind11 2.12 CONFIG REQUIRED)
message(STATUS "kinova_py: pybind11 ${pybind11_VERSION} at ${pybind11_DIR}, Python ${Python_EXECUTABLE}")

# =============================================================================
# The module
# =============================================================================
pybind11_add_module(kinova_py MODULE src/kinova_py.cpp)
target_include_directories(kinova_py PRIVATE ${kinova_sim_INCLUDE_DIRS})
target_link_libraries(kinova_py PRIVATE
  kinova_kinematics::kinova_kinematics_pic
  kinova_lowlevel::control_cycle_pic
  Eigen3::Eigen)

ament_get_python_install_dir(_python_install_dir)
install(TARGETS kinova_py LIBRARY DESTINATION "${_python_install_dir}")

# =============================================================================
# Tests
# =============================================================================
# Run with the venv interpreter against the module in the build tree, so the
# test never depends on the install step having run.
#
# Plugin autoload is off because the ROS environment puts its site-packages on
# PYTHONPATH, and the venv's pytest would then load ROS's launch_testing plugin,
# whose dependencies the venv does not carry. The test uses no plugins.
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_kinova_py test/test_kinova_py.py
    PYTHON_EXECUTABLE "${Python_EXECUTABLE}"
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR})
endif()

ament_package()
