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
# kinova_py is a Python package: the compiled binding (kinova_py._kinova_py) plus
# pure-Python modules beside it (sim_arm). The build tree gets the same layout
# under python/, so the tests import exactly what gets installed.
set(_package_build_dir "${CMAKE_CURRENT_BINARY_DIR}/python/kinova_py")

pybind11_add_module(_kinova_py MODULE src/kinova_py.cpp)
target_include_directories(_kinova_py PRIVATE ${kinova_sim_INCLUDE_DIRS})
target_link_libraries(_kinova_py PRIVATE
  kinova_kinematics::kinova_kinematics_pic
  kinova_lowlevel::control_cycle_pic
  Eigen3::Eigen)
set_target_properties(_kinova_py PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${_package_build_dir}")

set(_package_py_files __init__.py sim_arm.py plug_socket.py plug_scene.py insertion_env.py)
foreach(_py ${_package_py_files})
  configure_file(kinova_py/${_py} "${_package_build_dir}/${_py}" COPYONLY)
endforeach()

ament_get_python_install_dir(_python_install_dir)
install(TARGETS _kinova_py LIBRARY DESTINATION "${_python_install_dir}/kinova_py")
install(DIRECTORY kinova_py/ DESTINATION "${_python_install_dir}/kinova_py"
  FILES_MATCHING PATTERN "*.py")

# =============================================================================
# Tests
# =============================================================================
# Run with the venv interpreter against the package as assembled in the build
# tree. PYTHONPATH is REPLACED, not appended to: the sourced workspace puts the
# installed copy (and ROS's site-packages) ahead of anything appended, so an
# append would test whatever was installed last, and the venv's pytest would
# also pick up ROS's launch_testing plugin, whose dependencies it does not carry.
# The working directory is that same package root, because `python -m pytest`
# puts the working directory first on sys.path.
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_kinova_py test/test_kinova_py.py
    PYTHON_EXECUTABLE "${Python_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python"
    ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python)

  # The scene comes from kinova_sim's installed share directory, the copy a
  # consumer outside the workspace would load.
  get_filename_component(_kinova_sim_models_dir "${kinova_sim_DIR}/../models" ABSOLUTE)
  ament_add_pytest_test(test_sim_arm test/test_sim_arm.py
    PYTHON_EXECUTABLE "${Python_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python"
    ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python
        KINOVA_SIM_MODELS_DIR=${_kinova_sim_models_dir})

  ament_add_pytest_test(test_plug_scene test/test_plug_scene.py
    PYTHON_EXECUTABLE "${Python_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python"
    ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python
        KINOVA_SIM_MODELS_DIR=${_kinova_sim_models_dir})

  ament_add_pytest_test(test_arm_self_contact test/test_arm_self_contact.py
    PYTHON_EXECUTABLE "${Python_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python"
    ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python
        KINOVA_SIM_MODELS_DIR=${_kinova_sim_models_dir})

  # Twelve full episodes, four of them to the 30 s limit; the default 60 s timeout is too short.
  ament_add_pytest_test(test_insertion_env test/test_insertion_env.py
    PYTHON_EXECUTABLE "${Python_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python"
    TIMEOUT 900
    ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python
        KINOVA_SIM_MODELS_DIR=${_kinova_sim_models_dir})

  ament_add_pytest_test(test_plug_socket_physics test/test_plug_socket_physics.py
    PYTHON_EXECUTABLE "${Python_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/python"
    ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python)
endif()

ament_package()
