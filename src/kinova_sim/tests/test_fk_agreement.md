# test_fk_agreement — what each test checks, in plain words

File: `kinova_sim/tests/test_fk_agreement.cpp`
Run with: `colcon test --packages-select kinova_sim` (add `--build-base build_hw --install-base install_hw --test-result-base build_hw/test_results` for the hardware tree)

## Why these tests exist

We have **two separate descriptions of the same arm**, written by different people from
different sources:

- **MuJoCo** — a tree of body positions and rotations in `gen3.xml`, which came from
  Kinova's public URDF by way of MuJoCo Menagerie.
- **`computeFK`** — a classical Denavit–Hartenberg table typed into
  `kinova_kinematics/src/KinovaKinematics.cpp` from the Kinova User Guide.

If those two disagree, every number the simulator produces is measuring a slightly
different robot from the one the controller thinks it is driving. Positions, contact
normals and the task frame would all be quietly wrong, and nothing else in the project
would notice. These six tests are the one place that comparison happens.

### What makes the comparison fair

- **Same frame.** `base_link` is a direct child of `<worldbody>` with no position, no
  rotation and no joint, so MuJoCo's world frame *is* the arm's base frame.
- **Same point on the tool.** The MuJoCo site `pinch_site` sits where Kinova's
  **interface module frame** sits (User Guide Table 94, row "7 (to interface)";
  Figure 84: 61.5 mm above actuator 7). That is the tool-mounting face, which is exactly
  what `computeFK` reports when `tool_offset_z = 0`. So the test constructs
  `KinovaKinematics(0.0)` — no tool length on either side.
- **Joints found by name.** Joint values are written into MuJoCo's state by joint *name*
  (`joint_1` … `joint_7`) through `jnt_qposadr`, never by position in an array, so
  reordering the XML cannot fool the test.

| # | Test | What it rules out |
|---|------|-------------------|
| 1 | `P0_AllZeros` | A wrong π offset in the DH table, or the two tool frames being rotated relative to each other |
| 2 | `P1_SingleJointThirtyDegrees` | A reversed rotation axis or wrong offset, **localised to one joint** |
| 3 | `P2_RandomPoses` | Errors that only appear when several joints move together |
| 4 | `P3_NearJointLimits` | Errors at the edges of travel, which random sampling almost never reaches |
| 5 | `P4_ToolDownContactPose` | Disagreement at the actual pose we took hardware data in |
| 6 | `P5_ToolDownPlusTwoPiOnContinuousJoints` | Angle wrapping changing the answer |

---

## The two gates

Both are applied to **every single pose** in every group.

### Position: ‖p_fk − p_mj‖ ≤ 1.0 mm (hard), warning above 0.5 mm

The two descriptions are not expected to match *exactly*, and that is not a bug. Kinova's
Table 94 publishes link lengths rounded to **0.1 mm**, and the DH table was typed from
those rounded numbers while MuJoCo's body offsets came from the URDF. Seven links of
0.1 mm rounding accumulate to a few tenths of a millimetre. So:

- **0.1–0.5 mm is the expected band** — this is rounding, not an error.
- Above 0.5 mm the test prints a `WARNING`, because rounding alone no longer explains it.
- Above 1.0 mm the test **fails**: that is too large to be rounding and means a real
  difference in link geometry.

### Orientation: geodesic angle of R_fkᵀ·R_mj ≤ 0.01° (hard)

Orientation is held to a far tighter gate than position, and deliberately so. Every
rotation in both descriptions is an **exact multiple of 90°** — look at the quaternions in
`gen3.xml` (`0 1 0 0`, `1 1 0 0`, `1 -1 0 0`) and the `alpha` column of the DH table
(`PI`, `PI/2`). Multiples of 90° have exact representations, so there is no rounding to
absorb: the only residual possible is floating-point noise, around 1e-6 degrees.

That makes 0.01° an extremely sensitive tripwire. A genuinely rotated frame would show up
as 90°, or at least as a fraction of a degree — thousands of times the gate. There is no
middle ground where a real error hides.

The angle is computed the same way as `geodesicDeg()` in
`kinova_wrapper/tests/hardware/test_hw_fk_ik.cpp`: take the trace of R_fkᵀ·R_mj, clamp to
[−1, 1] before `acos` so floating-point drift past ±1 cannot produce a NaN.

---

## 1. P0_AllZeros — "do the two agree at the simplest possible pose?"

- **Pose:** all seven joints at 0. This is the arm pointing straight up.
- **Checks:** both gates, plus one extra and stricter check — the rotation between
  `computeFK`'s frame 7 and `pinch_site` must be the **identity matrix**, printed in full.
- **Why this pose:** every one of the π offsets on DH rows 2–7 is active at q = 0 and
  nothing else is, so a single mistyped offset shows up here and nowhere more cleanly.
  It is also the arm's singular pose (smallest singular value ≈ 5.7e-16), so no separate
  singular case is needed.
- **Why the extra identity check:** it separates two very different failures. A *frame
  offset* (the two tool frames rotated relative to each other) and a *kinematic error*
  (a joint turning the wrong way) would both show as "a large angle". Asserting identity
  at q = 0 says plainly which one you have.
- **If it fails:** the offset matrix is printed. **Do not subtract it and do not
  compensate for it.** A constant rotation between the two frames means we have
  misidentified which point on the tool we are comparing, and that has to be understood,
  not cancelled out.

## 2. P1_SingleJointThirtyDegrees — "one joint at a time"

- **Poses:** each joint alone at +30° and at −30°, all others at 0. 14 poses.
- **Why:** this is the diagnostic group. If joint 5's axis points the wrong way, or its
  offset is wrong, only the two poses that move joint 5 fail. With all joints moving at
  once you would see "something is wrong" but not *where*.
- **Why ±30°:** large enough that a sign error is unmistakable, small enough that no pose
  hits a joint limit or folds the arm into itself.
- **If it fails:** read which joint appears in the failing pose. That joint's DH row, or
  its body in `gen3.xml`, is the suspect.

## 3. P2_RandomPoses — "do they agree everywhere, not just on tidy poses?"

- **Poses:** 200 random poses from `std::mt19937_64` with seed **20261025** (printed when
  the test runs). Joints 2, 4 and 6 are drawn uniformly inside `SafetyBounds`; joints
  1, 3, 5 and 7 are drawn uniformly in (−π, π].
- **Why:** the first two groups only ever move one joint at a time. Some errors —
  particularly in how two consecutive rotations compose — only appear with several joints
  away from zero at once.
- **Why a fixed seed:** the same 200 poses every run, on every machine. A failure is
  reproducible and bisectable; a random seed would make a rare failure untriageable.
- **Why limits come from `SafetyBounds`:** the limits are read from `kinova_kinematics`,
  not typed in, so this group follows the safety filter automatically if its numbers change.
- **If it fails:** compare against P1. If P1 passed and this fails, suspect how rotations
  compose rather than a single joint.

## 4. P3_NearJointLimits — "the edges of travel"

- **Poses:** joints 2, 4 and 6 at +(limit − 0.01 rad) and −(limit − 0.01 rad), others 0.
  6 poses. Limits come from `SafetyBounds`.
- **Why:** 200 uniform samples essentially never land within 0.01 rad of a limit, yet
  those are exactly the configurations an insertion task reaches when the arm is folded
  near its travel. The 0.01 rad back-off keeps every pose strictly legal, so the test
  never depends on what MuJoCo does at a limit.
- **If it fails** while P2 passed: suspect something that only bites at large joint angles.

## 5. P4_ToolDownContactPose — "the pose we actually have hardware data for"

- **Pose:** the 19 Oct 2026 tool-down contact pose, given as Kortex reports it — wrapped
  into [0, 360) degrees: `357.24, 27.05, 179.26, 265.08, 1.03, 305.93, 85.99`.
- **Conversion:** the test converts those to signed degrees exactly as the control loop
  does, with a local copy of `toSignedDeg()` from
  `kinova_lowlevel/src/step1_loop.cpp:291` (duplicated because that definition is private
  to that file), then to radians. The conversion is printed so you can check it by eye:
  `357.24 → −2.76`, `265.08 → −94.92`, `305.93 → −54.07`.
- **Why:** every hardware force and position number we will compare the simulator against
  was taken at this pose. Agreement here is worth more than agreement at a pose we never
  visited.
- **If it fails:** the simulator cannot be compared to the hardware results at all, and
  validation against them is blocked.

## 6. P5_ToolDownPlusTwoPiOnContinuousJoints — "wrapping must not change anything"

- **Poses:** P4 with 2π added to joints 1, 3, 5 and 7 (the continuous ones).
- **Checks:** both gates at the shifted pose, and then the real claim — that *both*
  descriptions land on the same answer they gave for P4, to floating-point precision.
- **Why:** the control loop converts angles between wrapped [0, 360) and signed (−180,
  180] on every cycle, and continuous joints can legitimately sit at any multiple of a
  full turn. Adding a whole turn to a joint must be physically meaningless. If either side
  disagreed, some angle conversion would be lossy, and the bug would surface as a jump
  whenever a joint crossed the wrap point — intermittent and very hard to find later.
- **If it fails:** look for a conversion that is not periodic, on whichever side moved.

---

## What these tests do NOT check

- **Dynamics.** Only `mj_kinematics` runs: no gravity, no contact, no stepping. This is
  purely "where is the tool for this set of joint angles".
- **The tool length.** Both sides use `tool_offset_z = 0`, so the comparison is at the
  mounting face. The 0.113 m tool is not exercised here.
- **The force/torque sensor** site, its axes or its sign (that is `test_ft_sign`).
- **Whether the arm moves the same way over time** — that is the closed-loop runs.

## Measured result, 25 Oct 2026

All six groups pass in both build trees. 222 poses in total.

| Group | n | max position | max orientation |
|---|---|---|---|
| P0 all zeros | 1 | 0.2641 mm | 2.958e-06° |
| P1 single joint ±30° | 14 | 0.2813 mm | 3.622e-06° |
| P2 random (seed 20261025) | 200 | 0.4689 mm | 4.183e-06° |
| P3 near limits | 6 | 0.2872 mm | 3.622e-06° |
| P4 tool-down pose | 1 | 0.3702 mm | 3.195e-06° |
| P5 tool-down +2π | 1 | 0.3702 mm | 2.091e-06° |

Worst case overall: **0.4689 mm** and **4.183e-06°**, against gates of 1.0 mm and 0.01°.
No pose exceeded the 0.5 mm warning threshold. The P0 rotation offset is the identity
matrix to twelve decimal places.

The position residual sits in the predicted 0.1–0.5 mm rounding band and is **systematic,
not random**: at q = 0 the gap is almost entirely in one axis (y: 0.25 mm, z: 0.085 mm),
which is the signature of rounded link lengths rather than a frame error. The orientation
residual is at float-rounding level, ~3400× below its gate, confirming the two frames are
genuinely the same frame.
