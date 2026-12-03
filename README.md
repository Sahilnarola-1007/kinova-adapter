# kinova-adapter

[![CI](https://github.com/Sahilnarola-1007/kinova-adapter/actions/workflows/ci.yml/badge.svg)](https://github.com/Sahilnarola-1007/kinova-adapter/actions/workflows/ci.yml)

A per-robot adapter for running a force-conditioned manipulation policy on a cobot that is
driven through a position or velocity interface. It contains a Kinova Kortex interface, a
1 kHz low-level loop (damped-least-squares differential IK, a three-site safety filter, an
admittance reflex on the contact normal, and a gravity-compensated wrist F/T sensor), a MuJoCo
model of the arm with its F/T sensor, and the Kinova body backend that runs the same compiled
control chain under MuJoCo for plug insertion. The policy side (the contract specification, the
insertion environment and training) is in [portable-force-skill](https://github.com/Sahilnarola-1007/portable-force-skill), which reaches this repository only through
that body backend. Hardware evidence comes from one Kinova Gen3 7-DOF. The claim this code is
built to support is **architectural portability**: a frozen policy talks to the robot only
through a fixed interface contract, and everything robot-specific sits below that contract,
where a port rewrites it. It is not a claim that the stack is hardware-agnostic. No trained
policy exists yet.

## Highlights

- **A 1 kHz loop on a real Gen3** with its own DLS IK, safety filter and admittance reflex
  ([measured](#r-chain)).
- **Hardware force control:** 5 N hold at 4.999 ± 0.128 N ([rigid hold](#r-hold)) and a wipe at
  4.976 ± 0.443 N ([wipe](#r-wipe)), 100 % in contact.
- **0 safety-filter interventions and 0 aborts across the hardware runs**, with the chain's own
  compute at p50 about 10 µs of the 1 ms budget ([guards](#r-guards)).
- **The same compiled chain runs in MuJoCo**, as the body backend of a gymnasium insertion
  environment ([simulation sweep](#r-sweep)).

## Interface contract

The policy sees and commands only task-frame and tool-frame quantities. The task frame comes
from the target pose; its +z is the press or insertion direction.

**Action** (6, task frame):

| Index | Channel | Unit |
|---|---|---|
| 0 | `f_des`, desired force along the contact normal (task +z) | N |
| 1–2 | `vx`, `vy`, tangential velocity | m/s |
| 3–5 | `wx`, `wy`, `wz`, angular velocity | rad/s |

There is no `vz` channel: motion along the normal is produced below the contract by the
admittance reflex from `f_des` and the measured normal force, so force and velocity are never
commanded on the same axis. Orientation is commanded as angular velocity, not as a rotation.

**Observation** (39, built in physical units by `kinova_py.body`):

| Slice | Content | Frame |
|---|---|---|
| 0–17 | Wrench, 3 samples per policy step (oldest first), each (Fx, Fy, Fz, τx, τy, τz), gravity-compensated | tool |
| 18–20 | Tool-tip position | task |
| 21–26 | Orientation: first two columns of R_task_tool = R_base_taskᵀ · R_base_tool, R_base_tool from FK of the measured joints, no Gram-Schmidt | task |
| 27–32 | Tool twist, linear then angular | task |
| 33–36 | Phase one-hot: APPROACH, CONTACT, INSERT, SEATED | — |
| 37 | Last commanded `f_des` | — |
| 38 | `f_des` − measured normal force | — |

Joint angles, joint velocities, torques, motor currents and manipulability are never in the
observation or the reward. The phase count is one constant (`kNumPhases`); the observation width
is derived from it. Every channel is then divided by a fixed scale, the same for every body;
the layout and the scales are specified in [portable-force-skill](https://github.com/Sahilnarola-1007/portable-force-skill) (`contract.py`), whose conformance test checks
this body's observation against them.

## Layers

```mermaid
flowchart TB
    P["Policy, ~30 Hz<br/>(one action held for 33 cycles)"]
    C[["Contract<br/>action 6 · observation 39"]]
    subgraph A["Adapter, per robot, 1 kHz"]
        direction TB
        G["GravityCompensator<br/>tared, gravity-compensated wrench, tool frame"]
        R["Admittance reflex<br/>f_des, f_n → vz along task +z"]
        S["SafetyFilter<br/>speed limits (task) → workspace box (base) → joint limits"]
        I["DLS differential IK<br/>twist → joint rates → integrated joint positions"]
    end
    B["Kinova Kortex low-level servoing (hardware)<br/>or MuJoCo 3.15.0 (simulation)"]
    P --> C --> A --> B
    B -- "joint angles, F/T reading" --> A
```

The chain inside `ControlCycle::step()` runs in this order: FK → project force onto the normal
→ reflex → twist → speed limits (task frame) → rotate to base → workspace box (base frame) →
DLS → joint limits → integrate. `GravityCompensator` runs before `step()`, on the observation
side. The same compiled `ControlCycle` runs on hardware (`step1_loop`) and in simulation
(through the `kinova_py` binding).

Joint commands are integrated from the previous command, not from the measured joints
(commanded anchor); the servo-gain evidence for that choice is in
[kinova-servo-gain](https://github.com/Sahilnarola-1007/kinova-servo-gain).

## Packages

| Package | Role |
|---|---|
| `kinova_kinematics` | FK, Jacobian and DLS IK for the Gen3 on Eigen, plus the three-site `SafetyFilter` |
| `kinova_lowlevel` | `ControlCycle` (the whole chain, no clock, no I/O), loop constants, `GravityCompensator`, `PhaseDetector`, and `step1_loop`, the 1 kHz Kortex low-level runner |
| `kinova_wrapper` | High-level Kortex C++ wrapper and the mock Kortex SDK used by default builds and tests |
| `mae_sensor_driver` | ROS 2 node for the MAE F/T sensor: UDP in, tool-frame `WrenchStamped` on `/wrench_raw` |
| `kinova_sim` | MuJoCo model of the Gen3 (from MuJoCo Menagerie, edits listed in `PROVENANCE.md`), the F/T sensor and tool, the wipe scene, and the model guard tests |
| `kinova_py` | pybind11 module exposing the C++ chain to Python; `SimArm`, the per-episode insertion scene, the Kinova body backend for the insertion task (`kinova_py.body`), and the surface and sweep scripts |

## Build and test

Developed on Ubuntu 24.04 with ROS 2 Jazzy. Run every colcon command from the repository root,
in a shell with ROS sourced. There are two separate build trees: mock (`build/`, `install/`)
and hardware (`build_hw/`, `install_hw/`). Never source both install trees in one shell.

```bash
git clone https://github.com/Sahilnarola-1007/kinova-adapter
cd kinova-adapter
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
```

| Build | Needs | What it builds |
|---|---|---|
| Mock, no sim | ROS 2, Eigen | everything except `kinova_sim` and `kinova_py`, against the mock Kortex SDK |
| Mock (default) | the above + MuJoCo 3.15.0 + Python venv | all packages, mock Kortex SDK |
| Hardware | the above + Kortex C++ API | all packages, linked against the real Kortex SDK |
| Hardware, no sim | ROS 2, Eigen, Kortex C++ API | everything except `kinova_sim` and `kinova_py` |

**Mock, no sim:**

```bash
colcon build --packages-skip kinova_sim kinova_py \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-skip kinova_sim kinova_py
colcon test-result --verbose
```

**Simulation prerequisites** (once). MuJoCo is found at `~/.mujoco/mujoco-3.15.0`; pass
`-DMUJOCO_DIR=/path` in `--cmake-args` to use another location. The build checks the version.
The Python venv must exist at `~/venvs/kinova_sim` (or pass `-DPython_EXECUTABLE=/path/to/python3`).
Do not activate the venv in the shell that runs colcon.

```bash
mkdir -p ~/.mujoco
curl -L https://github.com/google-deepmind/mujoco/releases/download/3.15.0/mujoco-3.15.0-linux-x86_64.tar.gz \
  | tar -xz -C ~/.mujoco
python3 -m venv ~/venvs/kinova_sim
~/venvs/kinova_sim/bin/python3 -m pip install -r src/kinova_py/requirements.txt
```

**Mock (default):**

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test
colcon test-result --verbose
```

**Hardware.** The Kortex C++ API is located through `KORTEX_DIR` (environment variable or
`-DKORTEX_DIR=...`); the build stops if `$KORTEX_DIR/lib/release/libKortexApiCpp.a` is missing.
Every build and test command for this tree needs the base flags below, or colcon silently uses
the mock tree.

```bash
export KORTEX_DIR=/path/to/kortex_api
colcon build --build-base build_hw --install-base install_hw \
  --cmake-args -DUSE_KORTEX_MOCK=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --build-base build_hw --install-base install_hw --test-result-base build_hw
colcon test-result --test-result-base build_hw --verbose
```

For a hardware build without the simulator, add `--packages-skip kinova_sim kinova_py` to the
build and test commands. The tests registered with colcon never connect to an arm; the
`test_hw_*` executables in `kinova_wrapper` are built only in the hardware tree and are run by
hand.

## Measured results

Every number below is in a tracked file; the source line gives the full table and the setup.
Hardware runs used DLS damping λ = 0.05. The current value is λ = 0.01, and no hardware run has
been made at 0.01 (`src/kinova_kinematics/design.md:642`).

**Hardware, Kinova Gen3 7-DOF**

| Result | Value | Conditions | Source |
|---|---|---|---|
| F/T sample delivered fresh to the 1 kHz loop | 93.9–96.1 % of cycles; never two stale cycles in a row | three 60 s runs; force logged only, the chain received 0 N | `src/kinova_lowlevel/docs/results/2026-10-15_force_path_hw.md:114-115` |
| Age of the F/T sample when the loop reads it | max 1.72 ms (p99.9 ≤ 1.15 ms) | as above; excludes the sensor → Python → DDS segment | `src/kinova_lowlevel/docs/results/2026-10-15_force_path_hw.md:116` |
| Loop's own compute per cycle (excluding the arm round trip) | p50 10–11 µs | as above | `src/kinova_lowlevel/docs/results/2026-10-15_force_path_hw.md:110` |
| <a name="r-chain"></a>Whole control chain per cycle, compute only | p50 9.1–9.5 µs, p99.9 26–39 µs | free space, scripted Cartesian motion, λ = 0.05, two runs (25 s, 60 s) | `src/kinova_kinematics/README.md:171` |
| Tracking overshoot on one axis | +15 % (tip y) | same runs, λ = 0.05 | `src/kinova_kinematics/README.md:177` |
| <a name="r-hold"></a>5 N hold, rigid surface (`hw_hold_rigid`) | f_n 4.999 ± 0.128 N, 100 % in contact | reflex P-only kp 0.0003 m/s per N, λ = 0.05, 77-cycle policy period; window first f_n ≥ 4.9 N → end of the 60 s run | `src/kinova_lowlevel/docs/results/2026-10-19_hw_hold_wipe.md:48` |
| <a name="r-wipe"></a>Wipe at 5 N, rigid surface (`hw_wipe_rigid`) | f_n 4.976 ± 0.443 N, 100 % in contact | as above; wipe along task x, \|vx\| ≤ 5 mm/s; window = the 37.5 s stroke | `src/kinova_lowlevel/docs/results/2026-10-19_hw_hold_wipe.md:49` |
| 5 N hold, sponge (`hw_hold`) | did not settle within 60 s; last 10 s 4.76 ± 0.12 N, still rising | as above | `src/kinova_lowlevel/docs/results/2026-10-19_hw_hold_wipe.md:50` |
| <a name="r-guards"></a>Guards and timing over the four hardware hold/wipe runs (free, sponge hold, rigid hold, wipe) | 0 HOLD cycles, 0 aborts, 0 safety-filter interventions, no overload; 0–11 missed deadlines per 60 000 cycles; own compute p50 6.7–11.0 µs | as above | `src/kinova_lowlevel/docs/results/2026-10-19_hw_hold_wipe.md:69-79` |
| High-level `SendTwistCommand()` call | ~73 ms per call, ~13 Hz loop ceiling | Kortex high-level API through `kinova_wrapper`, not the 1 kHz path | `src/kinova_wrapper/README.md:371` |

**Off-robot benchmarks (lab PC, RelWithDebInfo, SCHED_FIFO 80, pinned core)**

| Result | Value | Source |
|---|---|---|
| DLS IK solve, N = 10⁶ | mean 1.90 µs, p99.9 3.04 µs | `src/kinova_kinematics/README.md:142` |
| Safety filter, one full cycle | p99.9 ≤ 40 ns | `src/kinova_kinematics/README.md:152` |

**Simulation (MuJoCo 3.15.0)**

| Result | Value | Conditions | Source |
|---|---|---|---|
| FK agreement, `computeFK` vs MuJoCo | worst 0.4689 mm, 4.183e-06° | 222 poses, tool offset 0 | `src/kinova_sim/tests/test_fk_agreement.md:184` |
| F/T sensor model vs summed contact force | 0.29 % | steady press on the rigid block | `src/kinova_sim/tests/test_ft_sign.md:78` |
| Effective contact stiffness of the rigid block | 7.070 N/mm | same press | `src/kinova_sim/tests/test_ft_sign.md:80` |
| Gravity sag of the position servos at the hold pose | 4.248 mm at the tip | tool-down hold pose | `src/kinova_sim/tests/test_ft_sign.md:74` |
| <a name="r-sweep"></a>Reflex robustness, 5 N press on the block | 20 of 20 cells CONVERGED; settle time 7.2–144 s after first contact | contact stiffness 0.335–7.74 N/mm × reflex kp 0.0001–0.003 m/s per N, ki 0, λ = 0.01; settle = a 2 s window with force slope < 0.005 N/s and max reflex speed < 0.01 mm/s | `src/kinova_sim/docs/results/2026-12-02_sim_sweep/sweep_stdout.txt:267-286` |

## Limitations

- **No policy has been trained**, and none has run on hardware.
- **Cross-robot evaluation not started; planned: Gen3 6-DOF in simulation.**
- **Hardware runs used λ = 0.05.** Every hardware result above was taken at λ = 0.05; the hold
  at λ = 0.01 has not been run.
- **The approach law is not in `step1_loop`.** In the simulated body (`kinova_py.body`) the
  pre-contact descent speed is `kp · f_des`, set every policy step; the hardware runner still
  approaches at a fixed speed.
- **The 40 N overload limit** (`kForceOverloadN`) has not been checked against the MAE sensor's
  rating.
- **No explicit retract after an overload.** After the overload latch sets `f_des` to 0, nothing
  holds the tool off the surface once the contact switch drops.
- **Open defects in `kinova_wrapper`** (`src/kinova_wrapper/README.md:379`): `stopMotion()` does
  not clear the velocity-active flag, and a lock-ordering hazard between `setCartesianVelocity()`
  and the watchdog thread, found by inspection.

## License

Apache-2.0, see `LICENSE`. The Gen3 model files in `src/kinova_sim/models/gen3/` (`gen3.xml`
and the meshes) come from MuJoCo Menagerie and are BSD-3-Clause; see `src/kinova_sim/NOTICE`.
