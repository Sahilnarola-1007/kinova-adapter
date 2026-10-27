# test_model_loads — what each test checks, in plain words

File: `kinova_sim/tests/test_model_loads.cpp`
Run with: `colcon test --packages-select kinova_sim` (add `--build-base build_hw --install-base install_hw --test-result-base build_hw/test_results` for the hardware tree)

## Why these tests exist

The simulator is only useful if the simulated arm obeys the same rules as the real one.
These five tests are guards: each one checks a single property of the robot model
and fails loudly if someone (a person or a tool) changes it by accident.

All joints and actuators are looked up by **name** (`joint_2`, …), never by position in
the file, so reordering the XML cannot fool a test. Units are radians and seconds.

Which file a test loads matters, so the table names it. Test 1 loads `gen3.xml` on its
own, because it checks the vendored robot description as copied. Tests 2–5 load
`insertion_scene.xml`, the model the sim runner steps; the scene `<include>`s `gen3.xml`,
so those four guards cover the vendored file as well, and would also catch a scene-level
override of a property only `gen3.xml` sets today.

| # | Test | Loads | One-line summary |
|---|------|-------|------------------|
| 1 | `Gen3Xml.LoadsWithSevenJointsAndActuators` | `gen3.xml` | The model opens and has 7 joints and 7 motors |
| 2 | `Gen3Xml.JointRangesCoverSafetyBounds` | `insertion_scene.xml` | The sim's joint limits sit outside the safety filter's limits |
| 3 | `Gen3Xml.ContinuousJointsAreUnlimited` | `insertion_scene.xml` | Joints 1, 3, 5, 7 can spin freely, as on the real arm |
| 4 | `Gen3Xml.NoActuatorIsCtrlLimited` | `insertion_scene.xml` | MuJoCo never silently changes the command we send |
| 5 | `InsertionScene.TimestepIsOneMillisecond` | `insertion_scene.xml` | The scene steps at 1 ms, matching the 1 kHz control loop |

---

## 1. LoadsWithSevenJointsAndActuators — "does the model even open?"

- **Checks:** `gen3.xml` loads without error; it has `nq = 7` joint positions and `nu = 7` actuators.
- **Why:** the Gen3 is a 7-joint arm with one motor per joint. Everything downstream
  (IK, safety filter, controller) assumes 7.
- **If it fails:** the file is broken, a mesh is missing, or the model is no longer a 7-DOF Gen3.

## 2. JointRangesCoverSafetyBounds — "the sim's wall is behind the filter's wall"

- **Checks:** in `insertion_scene.xml`, for joints 2, 4 and 6 (the only joints with limits),
  the simulator's joint range is **at least as wide** as the limits the SafetyFilter
  enforces. The limits are read
  from `SafetyBounds` in `kinova_kinematics`, not typed into the test, so the test follows
  the filter if the filter's numbers ever change.
- **Why:** the SafetyFilter must always be the thing that stops the arm. The simulator's
  joint limit is only a backstop in case the filter has a bug. If the sim limit were
  tighter, MuJoCo would quietly stop the arm first, and the filter's intervention counter
  would under-report.
- **Current values:** sim range = SafetyBounds + 0.05 rad (±2.3015 / ±2.6300 / ±2.1496 rad).
- **If it fails:** someone narrowed a joint range in the XML, or widened `SafetyBounds`
  without widening the model.

## 3. ContinuousJointsAreUnlimited — "joints 1, 3, 5, 7 have no limit"

- **Checks:** joints 1, 3, 5 and 7 carry no range in `insertion_scene.xml`.
- **Why:** on the Gen3 these joints rotate continuously. `SafetyBounds` marks them as
  unlimited (±1e9). A limit in the sim would be a constraint the real arm does not have,
  so the sim would behave differently from hardware.
- **If it fails:** someone added a `range` to one of these joints.

## 4. NoActuatorIsCtrlLimited — "MuJoCo does not edit our commands"

- **Checks:** no actuator in `insertion_scene.xml` has a `ctrlrange` (control limit).
- **Why:** a `ctrlrange` makes MuJoCo silently clip the target angle we send.
  Two problems follow:
  1. The real arm does not do this in low-level servoing (Kinova support, written answer,
     4 Oct 2026), so the sim would differ from hardware.
  2. Our controller builds each new target from the previous target it sent
     (`q_send += q_dot · dt`), never from the measured angle. If MuJoCo clipped a target,
     the controller's idea of the target and the motor's actual target would drift apart
     permanently, with no error message.
- **If it fails:** someone added a `ctrlrange` back to an actuator.

## 5. TimestepIsOneMillisecond — "the scene runs at 1 kHz"

- **Checks:** `insertion_scene.xml` (the scene the sim runner will use) has
  `timestep = 0.001 s`. It also checks that the arm inside the scene still has 7 joints
  and still uses the `implicitfast` integrator.
- **Why:** the control loop runs every 1 ms, and each loop step advances the physics by
  one step, so the two must match. The extra checks prove the scene really pulled in
  `gen3.xml` and that setting the timestep did not reset other physics settings.
- **Note:** `gen3.xml` on its own still says 0.002 s (MuJoCo's default). Only the scene
  sets 1 ms, so the sim must always load the scene, not `gen3.xml` directly.
- **Known duplication:** the expected value 0.001 is copied from `kDtS` in
  `kinova_lowlevel/src/step1_loop.cpp`, because that constant is private to that file.
  A shared header will replace it and this copy is then removed.
- **If it fails:** the scene's timestep was changed, the include path broke, or an
  `<option>` override wiped another setting.

---

## What these tests do NOT check

- That the simulated arm moves like the real one (that is `test_fk_agreement`).
- The force/torque sensor site and its sign (that is `test_ft_sign`).
- That the joint-limit backstop never activates during an episode (a closed-loop run check).
