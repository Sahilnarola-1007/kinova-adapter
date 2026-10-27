# ControlCycle tests

This page explains every test in `tests/test_control_cycle.cpp`: what it checks, why that matters on a real arm, and how the test does it.

Every test has the same four parts: **Goal** (what the test does), **Why it is needed**, **How, in plain words**, and **How, in code** (the key lines from the test).

There are 24 tests. They need no robot, no Kortex SDK and no mock. Each one builds a `ControlCycle`, calls `step()` with numbers we choose, and checks the numbers that come back.

## Contents

- [What is being tested](#what-is-being-tested)
- [How to run](#how-to-run)
- [How to read a test](#how-to-read-a-test)
- [The rule for the normal axis](#the-rule-for-the-normal-axis)
- [All 24 tests at a glance](#all-24-tests-at-a-glance)
- [Part 1: the chain](#part-1-the-chain-tests-1-to-10)
- [Part 2: the reflex and the approach switch](#part-2-the-reflex-and-the-approach-switch-tests-11-to-24)
- [Do the tests really catch bugs?](#do-the-tests-really-catch-bugs)
- [What these tests do not cover](#what-these-tests-do-not-cover)

## What is being tested

`ControlCycle::step()` runs once every millisecond. It takes:

| Input | Meaning |
|---|---|
| `q_meas` | where the joints are now, in radians |
| `action` | what the policy wants: a force `f_des` and five velocities (`vx`, `vy`, `wx`, `wy`, `wz`) |
| `f_n_meas` | the measured contact force in newtons, positive when pressing into the surface |
| `dt` | the loop period in seconds |

It returns a `CycleResult`:

| Output | Meaning |
|---|---|
| `q_send` | the joint target to send to the arm, in radians |
| `ik_ok` | `false` when no valid target could be computed; the old target is then re-sent |
| `w` | how far the arm is from a singular pose; `NaN` means it could not be computed |
| `vz` | the speed chosen for the contact-normal axis, in m/s |
| `in_contact` | `true` while the measured force says the tool is touching |

The policy has no `vz` channel. Motion along the contact normal (task `z`) is decided inside `ControlCycle` from the force. That decision is the "reflex and approach switch" tested in Part 2.

## How to run

```bash
colcon build --packages-select kinova_lowlevel
colcon test  --packages-select kinova_lowlevel --event-handlers console_direct+
colcon test-result --verbose
```

To run one test by name:

```bash
./build/kinova_lowlevel/test_control_cycle --gtest_filter='ControlCycle.ContactTurnsOnAndOffAtDifferentForces'
```

## How to read a test

Every test follows the same three moves:

1. **Build** a `ControlCycle` at a known joint pose.
2. **Call** `step()` once or many times with a chosen action and a chosen force.
3. **Check** the result with `EXPECT_...` lines.

A few helpers are shared by all tests:

| Helper | What it gives | Why |
|---|---|---|
| `bentConfig()` | joints `{0, 0.5, 0, -1.5, 0, 1.0, 0}` rad | The all-zero pose is the arm straight up, which is singular. A bent arm can move in every direction, so motion tests mean something. |
| `permissiveBounds()` | safety limits with the workspace box opened to ±10 m | The box would cancel the motion the tests want to see. Force, speed and joint limits stay real. |
| `rotZ90()` | a quarter turn about `z` | A simple task frame for the rotation test. |
| `taskZDown()` | a half turn about `x`, so task `z` points down | The frame of the flat-surface test: `z` into the surface. |
| `corruptedMeasurement()` | `bentConfig()` with one joint set to `NaN` | Stands in for a dropped or broken feedback packet. |
| `sameTarget(r, q)` | `true` if `r.q_send` equals `q` exactly | Short way to say "the target did not move". |

Part 2 also uses five numbers copied from `ControlCycle.hpp`. If one changes there, change it in the test file too.

| Constant | Value | Meaning |
|---|---|---|
| `kKp` | 0.0003 m/s per N | reflex gain |
| `kFOn` | 1.0 N | contact turns on at or above this force |
| `kFOff` | 0.5 N | contact turns off below this force |
| `kApproach` | 0.02 m/s | approach speed before contact |
| `kReflexMax` | 0.02 m/s | largest speed the reflex may command |

## The rule for the normal axis

This is the rule Part 2 tests. Force is positive when pressing. Task `+z` points into the surface.

| Situation | What `vz` is |
|---|---|
| Not in contact, `f_des > 0` | fixed approach speed, `+0.02` m/s |
| Not in contact, `f_des` is zero or negative | `0` (stay still) |
| In contact | the reflex: `vz = Kp * (f_des - f_meas)`, plus an integral term if `Ki` is set |
| Measured force is `NaN` or infinite | `0`, and the contact state is left as it was |

Two details:

- A negative or `NaN` `f_des` is treated as `0`.
- Contact turns **on** at 1.0 N and **off** below 0.5 N. Between the two, the state stays as it was.

## All 24 tests at a glance

| # | Test | What it checks in one line |
|---|---|---|
| 1 | `ZeroActionLeavesTargetAtSeed` | Asking for nothing moves nothing. |
| 2 | `ZeroActionDoesNotDriftOverAThousandCycles` | Asking for nothing 1000 times still moves nothing. |
| 3 | `TargetAdvancesEveryCycleFromPreviousTarget` | Each cycle adds one step to the last target, not to the measurement. |
| 4 | `CorruptMeasurementReportsFailureAndNaNManipulability` | A broken measurement is reported, not hidden. |
| 5 | `TargetIsFrozenForTheWholeHold` | While the measurement is broken, the target does not move. |
| 6 | `FirstCycleAfterHoldAdvancesByExactlyOneStep` | After a broken spell, the arm does not jump. |
| 7 | `CommandedVelocityMovesTheToolAlongThatAxis` | 10 mm/s along x for 1 s moves the tool about 10 mm along x. |
| 8 | `TaskFrameRotatesLinearAndAngularHalvesAlike` | The task frame turns both the linear and the angular part of the command. |
| 9 | `LimitsThatFireAreCounted` | When a safety limit acts, the counter shows it. |
| 10 | `CorruptActionStopsTheArmWithoutReportingFailure` | A `NaN` in the action stops the arm and is counted. |
| 11 | `ZeroForceCommandWithoutContactDoesNotMove` | No force asked and no contact: the axis stays still. |
| 12 | `ZeroForceCommandInContactBacksOffThenStops` | No force asked while pressing: back off, then stop. |
| 13 | `NegativeForceCommandBehavesLikeZero` | A negative force command is the same as zero. |
| 14 | `ApproachesAtFixedSpeedBeforeContact` | Before contact the axis moves at +0.02 m/s. |
| 15 | `ApproachMovesTheToolAlongTaskZ` | The approach really moves the tool along task z. |
| 16 | `ReflexPressesWhenForceIsLowAndBacksOffWhenHigh` | Too little force: press. Too much: back off. |
| 17 | `ReflexRegulatesToTheLimitedForce` | The reflex aims at the limited force, never the raw command. |
| 18 | `ContactTurnsOnAndOffAtDifferentForces` | Contact on at 1.0 N, off below 0.5 N. |
| 19 | `ForceHoveringAtTheThresholdSwitchesOnce` | A force wobbling at 1.0 N switches contact once, not every cycle. |
| 20 | `IntegralUsesTheDtArgument` | The integral uses the real `dt`, not a fixed number. |
| 21 | `ContactLostReturnsToApproachWithZeroIntegral` | Losing contact clears the integral. |
| 22 | `IntegralDoesNotWindUpAtTheOutputLimit` | The integral stops growing when the output is at its limit. |
| 23 | `NonFiniteForceStopsTheAxisAndKeepsTheContactState` | A `NaN` force stops the axis and keeps the contact state. |
| 24 | `NonFiniteForceCommandIsCountedAndTreatedAsZero` | A `NaN` force command is counted and treated as zero. |

---

## Part 1: the chain (tests 1 to 10)

These tests check the path from a commanded twist to a joint target: assemble the twist, rotate it into the base frame, solve for joint speeds, limit them, and add one step to the target.

### 1. `ZeroActionLeavesTargetAtSeed`

**Goal.** A zero action must give back exactly the joint target the cycle started with.

**Why it is needed.** Any leftover constant in the chain, any twist element that was never set, or a reflex that returns something when it should return nothing would make the arm creep while nobody is commanding it.

**How, in plain words.** One `step()` with an empty `Action` and zero force. Every joint must be bit-for-bit equal to the start.

**How, in code.**

```cpp
const CycleResult r = cycle.step(q0, Action{}, 0.0, kDt);
ASSERT_TRUE(r.ik_ok);
EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]);
```

### 2. `ZeroActionDoesNotDriftOverAThousandCycles`

**Goal.** The same, held for 1000 cycles (one second of real time).

**Why it is needed.** A tiny error per cycle is invisible once and obvious after a thousand.

**How, in plain words.** Call `step()` 1000 times with an empty `Action`, then compare to the start.

**How, in code.**

```cpp
for (int k = 0; k < 1000; ++k) r = cycle.step(q0, Action{}, 0.0, kDt);
EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]);
```

### 3. `TargetAdvancesEveryCycleFromPreviousTarget`

**Goal.** Each cycle must add its step to the **previous target**, never to the measured position.

**Why it is needed.** If the step were added to the measurement, the target could never get more than one step ahead of the arm, and the arm would move at a small fraction of the commanded speed. This bug was in the code once and cost about 96% of the commanded motion. It cannot be seen in a one-cycle test.

**How, in plain words.** Keep the measurement frozen at `q0` and ask for `vx = 0.01` m/s ten times. The Jacobian is the same every cycle, so every step is the same. After ten cycles the target must be exactly ten steps away.

**How, in code.**

```cpp
const CycleResult first = cycle.step(q0, a, 0.0, kDt);   // one step
// ... nine more cycles with the same frozen q0 ...
EXPECT_NEAR(r.q_send[i] - q0[i], 10.0 * step_one[i], 1e-12);
```

### 4. `CorruptMeasurementReportsFailureAndNaNManipulability`

**Goal.** A `NaN` in the measurement must be reported two ways: `ik_ok == false` and `w == NaN`.

**Why it is needed.** `w = 0` is a real reading that means "the arm is at a singular pose". `w = NaN` means "could not compute at all". If a bad packet showed up as `0`, every bad packet would look like a geometry problem.

**How, in plain words.** One joint of the measurement is set to `NaN`.

**How, in code.**

```cpp
const CycleResult r = cycle.step(corruptedMeasurement(), a, 0.0, kDt);
EXPECT_FALSE(r.ik_ok);
EXPECT_TRUE(std::isnan(r.w));
```

### 5. `TargetIsFrozenForTheWholeHold`

**Goal.** While the solve is failing, the target must not move at all.

**Why it is needed.** The loop stops the arm by re-sending the last target. That only works if the target it gets back is the one already sent.

**How, in plain words.** Five good cycles move the target away from the start. Then 50 cycles with a corrupted measurement. In every one of them the target must equal the last good target exactly.

**How, in code.**

```cpp
const auto frozen = good.q_send;
for (int k = 0; k < 50; ++k) {
    const CycleResult r = cycle.step(corruptedMeasurement(), a, 0.0, kDt);
    EXPECT_DOUBLE_EQ(r.q_send[i], frozen[i]);
}
```

### 6. `FirstCycleAfterHoldAdvancesByExactlyOneStep`

**Goal.** The first good cycle after a failed spell must move by one step, not by everything that was "missed".

**Why it is needed.** If the target kept growing inside `ControlCycle` during the failed cycles, the first good cycle would hand the arm the whole built-up difference at once: a sudden jump in the command at 1 kHz.

**How, in plain words.** One good cycle measures the size of a step. Then 50 failed cycles. Then one good cycle, which must advance by exactly that one step.

**How, in code.**

```cpp
const CycleResult recovered = cycle.step(q0, a, 0.0, kDt);
EXPECT_NEAR(recovered.q_send[i] - before_recovery[i], step_one[i], 1e-12);
```

### 7. `CommandedVelocityMovesTheToolAlongThatAxis`

**Goal.** Command 10 mm/s along x for one second and the tool must travel about 10 mm along x, and very little along y or z.

**Why it is needed.** This is the only Part 1 test that checks a physical result. The others could all pass with a sign error or a transposed rotation somewhere in the middle. This one could not.

**How, in plain words.** Run 1000 cycles, feeding each new target back in as the next measurement (a perfect servo). Then use forward kinematics to see where the tool ended up. The distance window is wide on purpose: the damped solve always moves slightly less than asked.

**How, in code.**

```cpp
q_meas = r.q_send;                          // inside the loop
const Eigen::Vector3d moved = p_end - p_start;
EXPECT_GT(moved.x(), 0.5 * 0.01);
EXPECT_LT(moved.x(), 1.2 * 0.01);
EXPECT_LT(std::abs(moved.y()), 0.25 * moved.x());
EXPECT_LT(std::abs(moved.z()), 0.25 * moved.x());
```

### 8. `TaskFrameRotatesLinearAndAngularHalvesAlike`

**Goal.** The task frame must rotate both halves of the twist: linear velocity and angular velocity.

**Why it is needed.** If only the linear half were rotated, the tool would travel the right way and turn the wrong way, and nothing would report it.

**How, in plain words.** Two cycles that should be the same motion. One has no task frame and asks for motion along base `y`. The other has a 90° frame about `z` and asks along task `x`, which that frame turns into base `y`. Both give a linear and an angular value, so the two targets match only if both halves were rotated.

**How, in code.**

```cpp
in_task.setTaskFrame(rotZ90());
const CycleResult base = in_base.step(q0, along_base_y, 0.0, kDt);
const CycleResult task = in_task.step(q0, along_task_x, 0.0, kDt);
EXPECT_NEAR(task.q_send[i], base.q_send[i], 1e-12);
```

### 9. `LimitsThatFireAreCounted`

**Goal.** When a safety limit acts, the intervention counter must go up.

**Why it is needed.** "This run had zero bound violations" is only a claim you can make if the counter is known to work. A counter that never moves looks the same as a run that never needed it.

**How, in plain words.** Force two limits to act: a force command far above the limit, and a workspace box placed so the tool is already outside it in x. Then read the counters.

**How, in code.**

```cpp
bounds.ws_x_max = -100.0;
a.f_des = 1.0e6;
a.vx    = 0.01;
EXPECT_GT(cycle.interventions().force_scaled, 0u);
EXPECT_GT(cycle.interventions().workspace_refused, 0u);
```

Because this test sends a positive `f_des` with no contact, the normal axis also approaches at 0.02 m/s here. The test does not check the target, only the counters.

### 10. `CorruptActionStopsTheArmWithoutReportingFailure`

**Goal.** A `NaN` in the action must stop the arm, and the only record of it is the counter.

**Why it is needed.** The safety filter replaces a bad twist with zero, so the solve succeeds on "no motion". In a log this looks exactly like an arm that was told to stay still. The test pins that behaviour so nobody misreads it later.

**How, in plain words.** Set `vx = NaN`. The solve reports success, `w` is a normal number, the target does not move, and `non_finite_rejected` goes up.

**How, in code.**

```cpp
a.vx = std::numeric_limits<double>::quiet_NaN();
EXPECT_TRUE(r.ik_ok);
EXPECT_DOUBLE_EQ(r.q_send[i], q0[i]);
EXPECT_GT(cycle.interventions().non_finite_rejected, 0u);
```

---

## Part 2: the reflex and the approach switch (tests 11 to 24)

These tests check how `vz` is chosen from the force. Most of them read `r.vz` and `r.in_contact` directly.

### 11. `ZeroForceCommandWithoutContactDoesNotMove`

**Goal.** With no force asked for and no contact, the normal axis must not move.

**Why it is needed.** A real sensor rarely reads exactly zero. A reading of a fraction of a newton must not start the arm moving.

**How, in plain words.** Send an empty `Action` with three small forces, all below the 1.0 N contact threshold.

**How, in code.**

```cpp
for (const double f : {0.0, 0.3, 0.9}) {
    const CycleResult r = cycle.step(q0, Action{}, f, kDt);
    EXPECT_EQ(r.vz, 0.0);
    EXPECT_FALSE(r.in_contact);
    EXPECT_TRUE(sameTarget(r, q0));
}
```

### 12. `ZeroForceCommandInContactBacksOffThenStops`

**Goal.** With `f_des = 0` while the tool is pressing, the arm must back off. Once contact is lost it must stop.

**Why it is needed.** Zero is a force target like any other: "I want no force". Holding still would keep pressing. And once the tool is free, it must not turn round and approach again.

**How, in plain words.** Press with 5 N and `f_des = 0`: the reflex gives a negative `vz` and the target moves. Then drop the force to 0.2 N: contact is lost, `vz` is zero and the target stops.

**How, in code.**

```cpp
CycleResult r = cycle.step(q0, Action{}, 5.0, kDt);
EXPECT_NEAR(r.vz, -kKp * 5.0, kVzTol);       // backing off

r = cycle.step(q0, Action{}, 0.2, kDt);
EXPECT_FALSE(r.in_contact);
EXPECT_EQ(r.vz, 0.0);                        // stopped
```

### 13. `NegativeForceCommandBehavesLikeZero`

**Goal.** A negative `f_des` must give exactly the same motion as `f_des = 0`.

**Why it is needed.** A surface can only be pushed, not pulled, so a negative force is not a real command. A policy can still output one. It must not make the arm do anything a zero would not.

**How, in plain words.** Run two cycles side by side, one with `f_des = -7` and one with `f_des = 0`, and compare. No motion in free space; the same back-off in contact.

**How, in code.**

```cpp
a.f_des = -7.0;
rn = negative.step(q0, a, 4.0, kDt);
const CycleResult rz = zero.step(q0, Action{}, 4.0, kDt);
EXPECT_EQ(rn.vz, rz.vz);
EXPECT_TRUE(sameTarget(rn, rz.q_send));
```

### 14. `ApproachesAtFixedSpeedBeforeContact`

**Goal.** Before contact, `vz` is the fixed approach speed, positive along task z. The size of `f_des` does not change it.

**Why it is needed.** The tool should meet the surface at a known speed. If a bigger force command made the approach faster, a large `f_des` would mean a harder impact.

**How, in plain words.** Three different force commands, all with zero measured force.

**How, in code.**

```cpp
for (const double f_des : {2.0, 5.0, 12.0}) {
    a.f_des = f_des;
    const CycleResult r = cycle.step(q0, a, 0.0, kDt);
    EXPECT_FALSE(r.in_contact);
    EXPECT_NEAR(r.vz, kApproach, kVzTol);
}
```

### 15. `ApproachMovesTheToolAlongTaskZ`

**Goal.** The approach speed must reach the tool as real motion along the task z axis.

**Why it is needed.** `vz` is written into one row of the twist and then rotated by the task frame. If it landed in the wrong row, or skipped the rotation, the tool would move the wrong way. No other test would notice.

**How, in plain words.** Run one second of approach twice and check with forward kinematics. With the default frame, task z is base **up**, so the tool must rise about 20 mm. With `taskZDown()`, the tool must go **down** about 20 mm. Sideways motion must stay small.

**How, in code.**

```cpp
if (z_down) cycle.setTaskFrame(taskZDown());
// ... 1000 cycles, q_meas = r.q_send ...
const double along = z_down ? -moved.z() : moved.z();
EXPECT_GT(along, 0.5 * expected);            // expected = 0.02 m
EXPECT_LT(along, 1.2 * expected);
```

### 16. `ReflexPressesWhenForceIsLowAndBacksOffWhenHigh`

**Goal.** The sign of the reflex. Too little force must move the tool in. Too much must move it out. The right force must not move it.

**Why it is needed.** This sign decides whether force control is stable. With the sign flipped, the arm would push harder the more it is already pushing.

**How, in plain words.** `f_des = 5 N`, then three measured forces: 3 N, 8 N and 5 N.

**How, in code.**

```cpp
r = cycle.step(q0, a, 3.0, kDt);  EXPECT_NEAR(r.vz,  kKp * 2.0, kVzTol);  // press
r = cycle.step(q0, a, 8.0, kDt);  EXPECT_NEAR(r.vz, -kKp * 3.0, kVzTol);  // back off
r = cycle.step(q0, a, 5.0, kDt);  EXPECT_NEAR(r.vz,  0.0,       kVzTol);  // hold
```

### 17. `ReflexRegulatesToTheLimitedForce`

**Goal.** The reflex must aim at the force **after** the safety limit, not at the raw command.

**Why it is needed.** The force limit (15 N by default) is what keeps the arm from pressing too hard. If the reflex used the raw command, the limit would do nothing.

**How, in plain words.** Ask for 100 N while measuring 5 N. The reflex must behave as if the target were 15 N, and the counter must show the limit acted.

**How, in code.**

```cpp
a.f_des = 100.0;
const CycleResult r = cycle.step(q0, a, 5.0, kDt);
EXPECT_NEAR(r.vz, kKp * (bounds.f_n_max - 5.0), kVzTol);
EXPECT_EQ(cycle.interventions().force_scaled, 1u);
```

### 18. `ContactTurnsOnAndOffAtDifferentForces`

**Goal.** Contact turns on at 1.0 N and off below 0.5 N. In between, the state is whatever it was before.

**Why it is needed.** With a single threshold, a force sitting near it would flip the axis between approach speed and reflex speed every cycle.

**How, in plain words.** Walk the force up and down through the band and check the state at each point. A force of 0.75 N reads "free" on the way up and "in contact" on the way down.

**How, in code.**

```cpp
r = cycle.step(q0, a, in_band, kDt);       EXPECT_FALSE(r.in_contact);  // coming up
r = cycle.step(q0, a, kFOn, kDt);          EXPECT_TRUE(r.in_contact);   // on at 1.0
r = cycle.step(q0, a, in_band, kDt);       EXPECT_TRUE(r.in_contact);   // coming down
r = cycle.step(q0, a, kFOff, kDt);         EXPECT_TRUE(r.in_contact);   // still on at 0.5
r = cycle.step(q0, a, 0.9 * kFOff, kDt);   EXPECT_FALSE(r.in_contact);  // off below 0.5
```

### 19. `ForceHoveringAtTheThresholdSwitchesOnce`

**Goal.** A force that wobbles just above and below 1.0 N must switch contact once, not on every cycle.

**Why it is needed.** This is the practical reason for test 18. Real force signals are noisy.

**How, in plain words.** Alternate the force between 0.9 N and 1.1 N for 200 cycles and count how many times `in_contact` changes.

**How, in code.**

```cpp
const double f = (k % 2 == 0) ? kFOn - 0.1 : kFOn + 0.1;
const CycleResult r = cycle.step(q0, a, f, kDt);
if (r.in_contact != last) ++switches;
// after the loop
EXPECT_EQ(switches, 1);
```

### 20. `IntegralUsesTheDtArgument`

**Goal.** The integral must add up force error using the `dt` that was passed in.

**Why it is needed.** An older version of this controller integrated with a fixed 0.01 s while the loop ran at a different period, so the integral was wrong by the ratio of the two.

**How, in plain words.** Turn `Ki` on. Take one cycle with `dt = 0.001` and one with `dt = 0.075`, and check `vz` against the sum worked out by hand.

**How, in code.**

```cpp
cycle.setReflexGains(kKp, ki);
r = cycle.step(q0, a, 3.0, 0.001);
EXPECT_NEAR(r.vz, kKp * e + ki * (e * 0.001), kVzTol);
r = cycle.step(q0, a, 3.0, 0.075);
EXPECT_NEAR(r.vz, kKp * e + ki * (e * 0.001 + e * 0.075), kVzTol);
```

### 21. `ContactLostReturnsToApproachWithZeroIntegral`

**Goal.** When contact is lost, the axis goes back to the approach speed and the integral is cleared.

**Why it is needed.** An integral built up against one contact must not be waiting to be released into the next one. That would be a push nobody asked for at the moment of touching.

**How, in plain words.** Build up the integral for 500 cycles. Lose contact for one cycle. Touch again. The first cycle of the new contact must give exactly the same `vz` as the first cycle of the old one.

**How, in code.**

```cpp
const CycleResult first = cycle.step(q0, a, 3.0, kDt);
// ... 500 cycles in contact, integral grows ...
r = cycle.step(q0, a, 0.0, kDt);            // contact lost
EXPECT_NEAR(r.vz, kApproach, kVzTol);
r = cycle.step(q0, a, 3.0, kDt);            // contact again
EXPECT_NEAR(r.vz, first.vz, kVzTol);
```

### 22. `IntegralDoesNotWindUpAtTheOutputLimit`

**Goal.** While the reflex output is stuck at its limit, the integral must stop growing.

**Why it is needed.** If it kept growing, the output would stay stuck long after the force error was gone. Against a real surface that is a force overshoot.

**How, in plain words.** Use large gains so the output is pinned at the limit for 1000 cycles. Then remove the error. If nothing was stored, `vz` is zero straight away. Checked at both limits: +0.02 and -0.02 m/s.

**How, in code.**

```cpp
cycle.setReflexGains(0.01, 1.0);
for (int k = 0; k < 1000; ++k) r = cycle.step(q0, a, f_pinned, kDt);
EXPECT_NEAR(r.vz, limit, kVzTol);           // pinned
r = cycle.step(q0, a, a.f_des, kDt);        // error gone
EXPECT_NEAR(r.vz, 0.0, kVzTol);             // nothing stored
```

### 23. `NonFiniteForceStopsTheAxisAndKeepsTheContactState`

**Goal.** A force sample that is `NaN` or infinite must stop the normal axis for that cycle and leave the contact state alone.

**Why it is needed.** A broken sample says nothing about contact. The dangerous outcome is an arm that keeps approaching because a dead sensor "reads" no force.

**How, in plain words.** Send `NaN`, `+inf` and `-inf` first in free space, then in contact. Each time `vz` is zero, the target does not move and `in_contact` is unchanged. Then one good sample must behave normally again.

**How, in code.**

```cpp
for (const double bad : {nan, inf, -inf}) {
    r = cycle.step(q0, a, bad, kDt);
    EXPECT_EQ(r.vz, 0.0);
    EXPECT_TRUE(r.in_contact);               // unchanged
    EXPECT_TRUE(sameTarget(r, before));
}
```

### 24. `NonFiniteForceCommandIsCountedAndTreatedAsZero`

**Goal.** A `NaN` force **command** is replaced with zero, counted, and then handled like any zero command.

**Why it is needed.** The bad value is in the action, not the sensor, so the arm should neither approach nor keep pressing, and the event must be visible in the counters.

**How, in plain words.** Set `f_des = NaN`. In free space nothing moves. In contact the arm backs off as it does for zero. The counter goes up once per cycle.

**How, in code.**

```cpp
a.f_des = std::numeric_limits<double>::quiet_NaN();
r = cycle.step(q0, a, 0.0, kDt);   EXPECT_EQ(r.vz, 0.0);
r = cycle.step(q0, a, 4.0, kDt);   EXPECT_NEAR(r.vz, -kKp * 4.0, kVzTol);
EXPECT_EQ(cycle.interventions().non_finite_rejected, 2u);
```

---

## Do the tests really catch bugs?

A test that cannot fail proves nothing. To check, nine bugs were put into `ControlCycle.cpp` on purpose, one at a time, and the tests were run each time. Every bug made at least one test fail.

| Bug put in on purpose | Tests that caught it |
|---|---|
| Reflex sign flipped | 10 tests, including #16 |
| Fixed `dt` used instead of the `dt` argument | #20 |
| Approach speed made negative | #14, #15, #18, #21 |
| Approach even when `f_des = 0` | 7 tests, including #1, #2, #11 |
| Single contact threshold | #18, #19 |
| Integral not cleared on contact loss | #21 |
| `NaN` force not checked | #23 |
| Negative `f_des` not treated as zero | #13 |
| Force limit skipped | #17, #24 |

## What these tests do not cover

These are unit tests of the decision logic. They feed in a force number; they do not simulate a surface. So they say nothing about:

- how the force changes when the arm moves (surface stiffness),
- the delay between a command and the arm reaching it (servo lag),
- sensor noise, filtering or delay,
- whether the chosen gains and approach speed are stable on a real surface,
- loop timing.

Those belong to the mock spring-surface runs and to hardware tests.
