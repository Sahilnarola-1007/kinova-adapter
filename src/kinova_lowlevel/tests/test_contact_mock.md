# Contact tests on the mock

This page explains the tests in `tests/test_contact_mock.cpp`.

The tests in `test_control_cycle.cpp` feed `ControlCycle` a force number that we choose by hand. Here the force comes from a simulated surface, so the loop is closed: the arm moves, the surface pushes back, the controller reacts, and the arm moves again. No robot and no sensor are needed.

## Contents

- [The three parts](#the-three-parts)
- [One cycle of the simulated loop](#one-cycle-of-the-simulated-loop)
- [The start pose](#the-start-pose)
- [How to run](#how-to-run)
- [The 7 tests at a glance](#the-7-tests-at-a-glance)
- [The tests one by one](#the-tests-one-by-one)
- [What the mock leaves out](#what-the-mock-leaves-out)

## The three parts

| Part | File | What it does |
|---|---|---|
| The controller | `ControlCycle` | The real control chain, unchanged. |
| The arm | `kortex_mock.hpp` | A simple servo: each joint moves toward its command with a short lag. |
| The surface | `MockSurface.hpp` | A flat table that pushes back like a spring. |

The surface is one-sided. Above it the force is exactly zero. Below it:

```
force = stiffness x depth
```

It never pulls. A stiffness of `1.0e4` N/m means 10 N for every millimetre the tool tip is pushed in.

```cpp
double force(const std::array<double, 7>& q_true_rad) const {
    const double d = depth(q_true_rad);          // how far the tip is below the surface
    return (d > 0.0) ? stiffness_ * d : 0.0;
}
```

The tip height comes from the project's own forward kinematics, so the surface and the controller agree on where the tool is.

## One cycle of the simulated loop

The helper `runContact(stiffness, f_des, cycles)` runs the loop. Each cycle does the same work, in the same order, as `step1_loop.cpp`:

1. Send the last command to the mock arm and read back the joint positions.
2. Convert the joint positions from wrapped degrees to signed radians.
3. Ask the surface for the force at the arm's true position.
4. Call `ControlCycle::step()` with the joints, the action and that force.
5. If the result is valid, take the new joint target. If not, keep the old one.
6. Convert the target to wrapped degrees and stage it as the next command.

Before the first cycle the task frame is set once from the start pose, so task `z` is the tool axis and points into the surface.

`runContact` returns a small report:

| Field | Meaning |
|---|---|
| `first_contact_cycle` | the cycle when contact was first detected; `-1` if never |
| `contact_losses` | how many times contact was lost after the first touch (a bounce counter) |
| `peak_force` | the largest force seen, in N |
| `final_force` | the mean force over the last 0.5 s, in N |
| `final_ripple` | largest minus smallest force over the last 0.5 s, in N |
| `max_gap_deg` | the largest gap between a joint command and the joint, in degrees |
| `min_w` | the smallest manipulability seen (closeness to a singular pose) |
| `hold_cycles` | cycles where no valid joint target could be computed |

## The start pose

The mock normally starts with every joint at zero. That is the arm pointing straight up, which is a singular pose and cannot be used for a contact test. These tests start from a pose with the tool pointing straight down.

| Joint | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| Angle (degrees) | 0 | 30 | 180 | -90 | 0 | -60 | 90 |

At this pose, by the project's forward kinematics:

| Quantity | Value |
|---|---|
| Tool tip position | x = 0.483 m, y = 0.001 m, z = 0.212 m |
| Tool axis | straight down |
| Manipulability `w` | 0.078 |
| Margin to the joint limits | 99° on joint 2, 58° on joint 4, 60° on joint 6 |

The surface is placed 30 mm below the tool tip, so the approach takes about 1.5 s at 0.02 m/s.

## How to run

```bash
colcon build --packages-select kinova_wrapper kinova_lowlevel
colcon test  --packages-select kinova_lowlevel --event-handlers console_direct+
colcon test-result --verbose
```

These tests are only built with the mock (`-DUSE_KORTEX_MOCK=ON`, the default).

## The 7 tests at a glance

| # | Test | What it checks in one line |
|---|---|---|
| 1 | `MockSurface.NoForceAboveTheSurfaceAndNeverPulls` | Above the surface the force is exactly zero. |
| 2 | `MockSurface.ForceIsStiffnessTimesDepth` | Below the surface the force is stiffness times depth. |
| 3 | `StartPose.ToolPointsStraightDown` | The start pose has the tool pointing straight down. |
| 4 | `StartPose.IsWellConditionedAndInsideEveryLimit` | The start pose is not singular and is inside every limit. |
| 5 | `ContactMock.ZeroForceCommandStaysAtTheStartPose` | With no force asked for, the arm does not move. |
| 6 | `ContactMock.ApproachReachesTheSurfaceOnTime` | The tool comes down at the approach speed and touches when expected. |
| 7 | `ContactMock.SettlesAtTheCommandedForceOnASoftSurface` | On a soft surface the force settles at the commanded value. |

## The tests one by one

Every test has the same four parts: **Goal** (what the test does), **Why it is needed**, **How, in plain words**, and **How, in code** (the key lines from the test).

### 1. `MockSurface.NoForceAboveTheSurfaceAndNeverPulls`

**Goal.** While the tool tip is above the surface, the force is exactly zero.

**Why it is needed.** A real table cannot pull the tool down. If the mock surface gave a small force in free space, the controller would think it was in contact before it touched.

**How, in plain words.** Put the surface 0.5 m, 30 mm, 1 mm and 1 micrometre below the tip. The force must be exactly `0.0` every time.

**How, in code.**

```cpp
const MockSurface surface(tip_z - gap, 1.0e5, kTool);
EXPECT_EQ(surface.force(q), 0.0);
EXPECT_LT(surface.depth(q), 0.0);
```

### 2. `MockSurface.ForceIsStiffnessTimesDepth`

**Goal.** Below the surface, the force is `stiffness x depth`.

**Why it is needed.** Every closed-loop result depends on this one line. If it were wrong, a "stiff" run would not be stiff.

**How, in plain words.** Put the surface 0.5, 1 and 2 mm above the tip, for three stiffness values, and compare with the product worked out by hand.

**How, in code.**

```cpp
const MockSurface surface(tip_z + depth, k, kTool);
EXPECT_NEAR(surface.force(q), k * depth, k * 1e-12);
```

### 3. `StartPose.ToolPointsStraightDown`

**Goal.** At the start pose the tool axis points straight down.

**Why it is needed.** The task frame is taken from this pose. If the tool were tilted, the "normal" axis would not be normal to the surface.

**How, in plain words.** Take the rotation from forward kinematics. Its third column is the tool axis, and it must be `(0, 0, -1)`.

**How, in code.**

```cpp
const Eigen::Matrix3d R = kin.getRotation(kin.computeFK(toolDownStartPoseRad()));
EXPECT_NEAR(R(2, 2), -1.0, 1e-9);
```

### 4. `StartPose.IsWellConditionedAndInsideEveryLimit`

**Goal.** The start pose is far from a singular pose, far from every joint limit, and inside the workspace box.

**Why it is needed.** A contact test that starts next to a limit would be stopped by the safety filter, and the result would say nothing about the force controller.

**How, in plain words.** Check that manipulability is above 0.05, that every joint is at least 0.5 rad from its limit, and that the tool tip is at least 10 cm inside the default workspace box.

**How, in code.**

```cpp
EXPECT_GT(kin.manipulability(kin.computeJacobian(q)), 0.05);
EXPECT_GT(q[j], bounds.joint_pos_min[j] + kMarginRad);
EXPECT_LT(q[j], bounds.joint_pos_max[j] - kMarginRad);
```

### 5. `ContactMock.ZeroForceCommandStaysAtTheStartPose`

**Goal.** With `f_des = 0`, the arm stays where it started for the whole run.

**Why it is needed.** It proves the simulated loop is quiet when nothing is asked for: the start pose is held, nothing drifts, and no joint is sent the wrong way round.

**How, in plain words.** Run 2 s with `f_des = 0`. The tool must never touch, and the gap between command and joint must stay at zero.

**How, in code.**

```cpp
const ContactRun run = runContact(1.0e4, 0.0, 2000);
EXPECT_EQ(run.first_contact_cycle, -1);
EXPECT_LT(run.max_gap_deg, 1e-9);
```

### 6. `ContactMock.ApproachReachesTheSurfaceOnTime`

**Goal.** The tool comes down at the approach speed and touches the surface when expected.

**Why it is needed.** It checks the approach end to end: the speed, the direction (down, through the task frame) and the contact detection.

**How, in plain words.** The surface is 30 mm below the tip. At 0.02 m/s that is 1500 cycles. The servo lag makes the arm arrive a little late, so contact must come after cycle 1500 and before cycle 1600.

**How, in code.**

```cpp
const int expected = static_cast<int>(gap / 0.02 / kDt);   // 1500
EXPECT_GT(run.first_contact_cycle, expected);
EXPECT_LT(run.first_contact_cycle, expected + 100);
```

### 7. `ContactMock.SettlesAtTheCommandedForceOnASoftSurface`

**Goal.** On a soft surface, the force ends up at the commanded value and stays there.

**Why it is needed.** This is the whole point of the force controller, checked in the easiest case.

**How, in plain words.** Run 8 s against a 5 N/mm surface with `f_des = 5 N`. At the end the force must be within 0.05 N of 5 N and steady. Contact must never be lost, the peak force must stay below 5.5 N, and the arm must stay healthy on the way (small command gap, no singular pose, no failed solve).

**How, in code.**

```cpp
const ContactRun run = runContact(5.0e3, f_des, 8000);
EXPECT_EQ(run.contact_losses, 0);
EXPECT_NEAR(run.final_force, f_des, 0.05);
EXPECT_LT(run.final_ripple, 0.02);
EXPECT_LT(run.peak_force, f_des + 0.5);
```

## What the mock leaves out

The mock is a test harness. Its numbers are not measurements of the real arm.

- The servo is a simple first-order model with a gain fitted on one joint. The real servo is not documented.
- The surface is a perfect spring. It has no damping and no friction.
- The force is read with no noise and no delay.
- The arm is not pushed back by the force. Only the surface gives way.
- The loop period is exactly 1 ms every cycle.
