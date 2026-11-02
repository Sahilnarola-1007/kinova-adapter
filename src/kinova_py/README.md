# kinova_py

A pybind11 module that exposes the C++ control chain to Python. The compiled `ControlCycle`,
`SafetyFilter` and `KinovaKinematics` are the controller; Python only drives them, so the same
object code runs whether the caller is the arm's loop or a Python simulation.

## What is bound

| Python | C++ | Units / frame |
|---|---|---|
| `SafetyBounds` | `SafetyBounds` | all fields read/write; N, m/s, rad/s, m (BASE box), rad |
| `Action` | `kinova_lowlevel::Action` | f_des [N] along the contact normal; vx, vy [m/s]; wx, wy, wz [rad/s]; TASK frame |
| `CycleResult` | `kinova_lowlevel::CycleResult` | read-only; q_send [rad], vz [m/s] TASK z, f_n [N] |
| `InterventionCounter` | `InterventionCounter` | read-only counts |
| `ControlCycle` | `kinova_lowlevel::ControlCycle` | radians in, radians out; f_tool [N] computeFK TOOL frame |
| `kDtS`, `kLoopPeriodUs`, `kPolicyPeriodCycles`, `kGapAbortDeg`, `kHoldAbortCycles`, `kForceOverloadN`, `gateTangentialChannels`, `overloadTripped` | `kinova_lowlevel/LoopConstants.hpp` | as in the header |
| `ToolWrench`, `sensorToTool` | `kinova_sim/SensorToTool.hpp` | site axes in, TOOL frame out |

Joint vectors are Python lists of 7 floats; 3-vectors and 3x3 rotations are numpy arrays. Both
conversions copy, so editing an element of a returned array does not change the C++ object:
assign the whole field instead (`b.joint_pos_max = [...]`). `ControlCycle`'s damping argument is
named `lambda_`, because `lambda` is a Python keyword.

The module links `kinova_kinematics_pic` and `control_cycle_pic`, position-independent builds of
the same sources as `kinova_kinematics` and `control_cycle`. The non-PIC originals are left
untouched, so their benchmarked code generation does not change.

## Python environment

pybind11, pytest and numpy come from a virtual environment, pinned in `requirements.txt`. The
system and ROS copies of pybind11 are older than 2.12, the first release that supports NumPy 2,
so they cannot be used with the pinned numpy.

```bash
python3 -m venv ~/venvs/kinova_sim
~/venvs/kinova_sim/bin/python3 -m pip install -r src/kinova_py/requirements.txt
```

The build finds the interpreter at `~/venvs/kinova_sim/bin/python3` and asks it where pybind11
is. Do not activate the venv in the shell that runs colcon; the path is enough. To use a
different interpreter, pass `-DPython_EXECUTABLE=/path/to/python3` (and optionally
`-Dpybind11_DIR=...`) in `--cmake-args`.

## Build and test

From the workspace root, in a shell with ROS sourced and the venv NOT activated:

```bash
colcon build --packages-up-to kinova_py --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select kinova_py
```

The test runs with the venv interpreter against the module in the build tree.

## Using the module

```bash
source install/setup.bash
~/venvs/kinova_sim/bin/python3 -c "import kinova_py; print(kinova_py.kDtS)"
```
