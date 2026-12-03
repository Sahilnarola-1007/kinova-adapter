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
| `ControlCycle.setReflexGains(kp, ki)` | `kinova_lowlevel::ControlCycle::setReflexGains` | kp [m/s per N], ki [m/s per N.s]; rebuilds the reflex, so its integral restarts at zero |
| `kDtS`, `kLoopPeriodUs`, `kPolicyPeriodCycles`, `kWrenchStackSpacingCycles`, `kGapAbortDeg`, `kHoldAbortCycles`, `kForceOverloadN`, `gateTangentialChannels`, `overloadTripped` | `kinova_lowlevel/LoopConstants.hpp` | as in the header |
| `ToolWrench`, `sensorToTool` | `kinova_sim/SensorToTool.hpp` | site axes in, TOOL frame out |
| `GravityCompensator` | `kinova_lowlevel::GravityCompensator` | wrenches (6,) [N, N.m] TOOL frame; R (3, 3); q [rad]; `tare`/`tareAt` return the bias, `compensate`/`compensateAt` the corrected wrench, both None when refused; bad constructor parameters raise ValueError; `g` has no default |
| `Phase`, `kNumPhases`, `PhaseParams`, `PhaseDetector` | `kinova_lowlevel/PhaseDetector.hpp` | `Phase` values 0–3 = one-hot index; `PhaseParams(lead_m, seat_m)` [m], other fields read/write at their C++ defaults; `update(in_contact, depth_m)` once per cycle, depth [m] along TASK +z from the socket face, positive into the socket; `contactEnteredThisCycle()` true only on APPROACH → CONTACT; bad parameters raise ValueError |
| `KinovaKinematics` | `KinovaKinematics` | `KinovaKinematics(tool_offset_z)` [m], no default; `computeFK(q)` (4, 4) tool-tip pose, BASE, [m]; `getPosition(T)` (3,) [m]; `getRotation(T)` (3, 3), R_base_tool for computeFK; `computeJacobian(q)` (6, 7) BASE, rows 0–2 [m/rad], 3–5 [rad/rad]; q [rad] |
| `kDefaultLambda`, `kDefaultToolOffsetZ` | `kinova_lowlevel/ControlCycle.hpp` | ControlCycle's defaults; tool offset [m] |
| `ActionSource` | `kinova_lowlevel::ActionSource` | `at(t)`, t [s]; base class only, no constructor |
| `SurfaceTaskProfile` | `kinova_lowlevel::SurfaceTaskProfile` | all fields read/write; N, s, m |
| `SurfaceTaskSource` | `kinova_lowlevel::SurfaceTaskSource` | `onContact(t)`, `at(t)`, `wipeStart()`/`wipeEnd()`/`unloadStart()` [s], NaN before first contact |
| `ActionHolder` | `kinova_lowlevel::ActionHolder` | `value(cycle)`: once per cycle, in order; keeps its source alive |

Joint vectors are Python lists of 7 floats; 3-vectors and 3x3 rotations are numpy arrays. Both
conversions copy, so editing an element of a returned array does not change the C++ object:
assign the whole field instead (`b.joint_pos_max = [...]`). `ControlCycle`'s damping argument is
named `lambda_`, because `lambda` is a Python keyword. The constructor has no defaults; pass
`kinova_py.kDefaultLambda` and `kinova_py.kDefaultToolOffsetZ` to use the C++ ones.

`ActionSource` cannot be subclassed from Python: a Python-defined source would need a pybind11
trampoline, which is not provided. Use the bound C++ sources.

## The insertion scene

`kinova_py.plug_scene.build_plug_scene` writes one episode's insertion scene (kinova_sim's arm and MAE sensor, a holder, and the plug and socket of an insertion object the task supplies) and returns it with the tool offset; load it with `SimArm(path, contact=CONTACT_PLUG)`. The insertion object carries the plug and socket as MJCF geom fragments plus the lengths needed to mount and place them (listed in `plug_scene`'s docstring); kinova_py reads it by attribute and does not generate plugs.

## The Kinova body backend

`kinova_py.body.KinovaGen3Body` is the simulated Gen3 as a body backend for a contract task, body
name `kinova_gen3_7dof`. The insertion environment that uses it lives in
[portable-force-skill](https://github.com/Sahilnarola-1007/portable-force-skill); kinova_py
does not import that package.

| Call | Does |
|---|---|
| `KinovaGen3Body(models_dir=None, work_dir=None)` | scenes from kinova_sim's installed models; per-episode files in `work_dir` (a temporary directory by default, removed by `close()`) |
| `settled_tip(obj)` | TRUE `tool_tip` `(p [m], R)` in BASE at the settled tool-down start, socket parked out of reach |
| `reset(obj, socket_true, task_given, tool_offset_error_m, overlap_abort_m, rng, kp_gain=None)` | build the scene with the socket at `socket_true`, settle, tare, fresh `ControlCycle` and `PhaseDetector` on the GIVEN task frame `task_given` (each an `(origin [m], R)` pair in BASE); draws the reflex kp from `rng` unless `kp_gain` is given; returns the first `StepResult` |
| `step(cmd, stop=None)` | hold `cmd` = [f_des N, vx, vy m/s, wx, wy, wz rad/s] (GIVEN frame) for `kPolicyPeriodCycles` cycles; `stop(record)` is called every cycle and ends the step after a cycle it returns True on, unless an abort tripped there |
| `StepResult` | `obs` (39,) in physical units, `cycles` (one `CycleRecord` per cycle run), `abort` (`nan`, `overload`, `overlap`, `hold`, `gap`, checked in that order, or None), `stopped` |
| `CycleRecord` | `wrench_tool` (6,) gravity-compensated, TOOL frame; `f_n` [N]; `in_contact`; `phase`; `tip_base` (3,) TRUE tool_tip [m] BASE (privileged); `believed_depth_m` |
| `interventions()`, `kp`, `tool_offset_true`, `tool_offset_believed` | per-episode figures for a summary |
| `dt_s`, `policy_period_s`, `wrench_spacing_s`, `phase_names`, `f_n_max_N` | what the contract's conformance test checks |

## The simulated arm

`kinova_py.sim_arm.SimArm` loads a MuJoCo scene (normally kinova_sim's `wipe_scene.xml`) and
presents the arm in radians and newtons:

| Call | Does |
|---|---|
| `SimArm(scene_path, contact=CONTACT_WIPE)` | load; resolve joints, actuators, `tool_tip`, `ft_force` and `ft_torque` by name; `contact` picks the tool/workpiece geoms: `CONTACT_WIPE` (`handle_bar` / `block_top`, `bar_block` pair) or `CONTACT_PLUG` (any `plug_*` / any `sock_*` geom) |
| `seed(q_rad)` | set qpos and the servo targets to `q_rad`, zero the arm's qvel, `mj_forward` |
| `settle()` | 2000 steps at the current targets; raises if `‖qvel‖ ≥ 1e-3 rad/s` afterwards |
| `reset(q_rad)` | `mj_resetData`, then `seed` and `settle`; the model, and so the contact solref, is kept |
| `step(q_send_rad)` | set the targets, read, ONE `mj_step`; returns the pre-step `(q_rad, f_tool)` |
| `read()` | `(q_rad, f_tool)` without stepping |
| `step_wrench(q_send_rad)` | as `step()`, returning the pre-step `(q_rad, f_tool, t_tool)` |
| `read_wrench()` | `(q_rad, f_tool, t_tool)` without stepping; `t_tool` [N·m] about `ft_site`'s origin, the housing's tool-side face [SPEC — MAE support] torque is reported about the sensor's tool-side face, which is ft_site. |
| `tool_gravity_params()` | `(mass [kg], CoG [m], g [m/s²])` of body `tool` and all its descendants for a `GravityCompensator`: CoG from `ft_site`'s origin in the TOOL frame; raises if a descendant has a joint or gravity is not along world −z |
| `contact_summary()` | tool/workpiece contacts: `(count, summed normal force [N], deepest penetration [m], positive = overlap)`, same instant as the next `step()`'s reading |
| `contact_solref()` | `(stiffness, damping)` of the `bar_block` pair, or of the `plug_*` / `sock_*` geoms, positive in solref's direct form |
| `set_contact_solref(stiffness, damping)` | write the pair's (or those geoms') solref as `(-stiffness, -damping)`; solver coefficients, not N/m |
| `model`, `data` | the MuJoCo objects, e.g. for `mujoco.viewer` |

`f_tool` [N] is the force ON the tool in the computeFK TOOL frame, converted by the bound
`sensorToTool`, untared: taring is the caller's job, as on hardware. `q_rad` is qpos as-is, not
wrapped. The package imports `mujoco` only in `sim_arm` and `body`, so `import kinova_py` does not
need it.

The module links `kinova_kinematics_pic` and `control_cycle_pic`, position-independent builds of
the same sources as `kinova_kinematics` and `control_cycle`. The non-PIC originals are left
untouched, so their benchmarked code generation does not change.

## Python environment

pybind11, pytest, numpy and mujoco come from a virtual environment, pinned in `requirements.txt`. The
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

The tests run with the venv interpreter against the package as assembled in the build tree.

## Using the module

```bash
source install/setup.bash
~/venvs/kinova_sim/bin/python3 -c "import kinova_py; print(kinova_py.kDtS)"
~/venvs/kinova_sim/bin/python3 -c "from kinova_py.sim_arm import SimArm"
```

## Simulated surface run

`scripts/run_surface.py` drives `ControlCycle` against `SimArm` through approach, a 5 N press,
hold and unload, and writes one CSV row per cycle. From the workspace root, with ROS and the
workspace sourced:

```bash
source install/setup.bash
~/venvs/kinova_sim/bin/python3 src/kinova_py/scripts/run_surface.py [--out-dir DIR] [--scene XML] \
    [--kp KP --ki KI] [--contact-solref-k K] [--settle-s S] [--wipe-periods N]
```

The default output is `~/kinova_learning/runs/<timestamp>_sim_hold/log.csv`; the default scene is
kinova_sim's installed `wipe_scene.xml`.

| Option | Sets |
|---|---|
| `--kp`, `--ki` | reflex gains through `setReflexGains`; both or neither |
| `--contact-solref-k` | `bar_block` solref stiffness, direct form; damping scaled by `sqrt(k / k_scene)` so the damping ratio stays fixed |
| `--settle-s` | `SurfaceTaskProfile.settle_s` [s], first contact to the wipe window |
| `--wipe-periods` | `SurfaceTaskProfile.wipe_periods`; 0 leaves only settle and hold-after |
| `--max-cycles` | backstop on the run length, default 60000 |

An option left out is not written, so a bare run uses the scene, the C++ gains and the profile
defaults. The summary prints the solref and gains in use and the achieved contact stiffness,
f_n / penetration over the last second before unloadStart. The same figures, with the settings,
go to `summary.json` beside the CSV; the drivers below read that file.

`scripts/sweep_robustness.py [--out-dir DIR]` runs the surface run over a grid of contact solref
stiffness and reflex kp (`--kp` overrides the kp grid). Each cell holds the force for 302 s after
first contact and is judged on a settled window, not a predicted one: the settle instant is the
first time the preceding 2 s show an f_n slope below 0.005 N/s and a reflex speed below
0.01 mm/s, and the verdict comes from the 2 s after it. A cell with no settle instant within
300 s is NOT SETTLED, unless its last 2 s before that cap meet the instability rules. Verdicts
are UNSTABLE, NOT SETTLED, CONVERGED, DID NOT CONVERGE or STUCK; the rules, thresholds and their
order are in its docstring. It prints a per-cell report (settle time, time to within 0.1 N, peak
f_n after contact) and the verdict, achieved-stiffness and settle-time tables, and writes
`sweep_results.json`.

`scripts/calibrate_contact.py --out-dir DIR [--k K ...] [--settle-s S]` runs the surface run once
per solref stiffness, with no wipe window, and tabulates the achieved stiffness of each. It is a
measurement for choosing a sweep grid; nothing inverts it. The script sits in `scripts/` rather than the package
root because Python puts the script's directory first on `sys.path`, and at the root that
directory holds the source `kinova_py/`, which would shadow the installed package.
