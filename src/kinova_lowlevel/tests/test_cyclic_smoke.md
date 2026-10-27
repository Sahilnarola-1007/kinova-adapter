# Cyclic smoke test

This page explains the test in `tests/test_cyclic_smoke.cpp`.

It is the simplest test in the package. It contains no control code at all. It only checks the "plumbing": that we can read the arm's state, send it a command 1000 times a second, and that nothing moves when we ask it to stay still.

The test has four parts below: **Goal** (what the test does), **Why it is needed**, **How, in plain words**, and **How, in code**.

## Contents

- [What "smoke test" means](#what-smoke-test-means)
- [The pieces it uses](#the-pieces-it-uses)
- [How to run](#how-to-run)
- [The test: `CyclicSmoke.HoldPositionDoesNotMove`](#the-test-cyclicsmokeholdpositiondoesnotmove)
- [What this test does not cover](#what-this-test-does-not-cover)

## What "smoke test" means

A smoke test is the first, most basic check: switch it on and see that nothing goes wrong. It does not prove the system is correct. It proves the system is alive enough for the real tests to mean something.

## The pieces it uses

The test runs against the mock (`kinova_wrapper/kortex_mock.hpp`), which imitates the Kortex 1 kHz interface. No robot is needed.

| Piece | What it is |
|---|---|
| `TransportClientUdp`, `RouterClient` | The connection objects. On the real arm this is the UDP link on port 10001. |
| `BaseCyclicClient` | The 1 kHz channel. `RefreshFeedback()` reads the arm. `Refresh(command)` sends a command and reads the arm. |
| `BaseClient` | The slow channel. Used here only to switch the arm into low-level mode. |
| `mock_control::...` | Test-only controls: set a joint's start angle, fix the time step, read the true joint angle. |

Two settings at the top of the test keep it clean and repeatable:

| Line | Why it is there |
|---|---|
| `ScopedReset guard;` | The mock arm is one shared object for the whole test program. This resets it at the start and puts everything back at the end, so one test cannot disturb the next. |
| `set_fixed_dt(0.001);` | Makes every cycle exactly 1 ms. Without it the mock uses the real clock, and the result would depend on how busy the computer is. |

## How to run

```bash
colcon build --packages-select kinova_wrapper kinova_lowlevel
colcon test  --packages-select kinova_lowlevel --event-handlers console_direct+
colcon test-result --verbose
```

To run only this test:

```bash
./build/kinova_lowlevel/test_cyclic_smoke
```

It is only built with the mock (`-DUSE_KORTEX_MOCK=ON`, the default).

## The test: `CyclicSmoke.HoldPositionDoesNotMove`

**Goal.** Tell every joint to stay exactly where it already is, run 100 cycles, and check that no joint moved.

**Why it is needed.** Every other test of the loop builds on four basic actions: read the arm, switch to low-level mode, send a command, read the arm again. If one of them is wrong, the bigger tests fail in confusing ways. This test has no control maths in it, so if a joint drifts here the fault is in the plumbing, not in the controller.

It would catch, for example:

- a mock servo that moves on its own,
- a command built in the wrong order or for the wrong joint,
- a mismatch between the angle that is read and the angle that is sent,
- a start-up order that makes the arm jump on the first cycle.

**How, in plain words.**

1. Put two joints at angles that are not zero: joint 2 at 10° and joint 4 at -20°. If every joint started at zero, "nothing moved" would be too easy to pass.
2. Read where the arm is.
3. Build a command that asks each joint for exactly the angle just read. This is the rule the real loop follows too: the first command must ask the arm to stay put, otherwise it jumps.
4. Switch the arm into low-level mode.
5. Send that same command 100 times. Each time, the packet counters go up by one, as the real arm expects.
6. Read the true joint angles from the mock and compare them with the angles from step 2. They must match to within 0.000000001°.

**How, in code.**

Set the start angles and read the arm:

```cpp
kc::mock_control::seed_position(1, 10.0);     // joint 2
kc::mock_control::seed_position(3, -20.0);    // joint 4

const auto fb0 = cyclic.RefreshFeedback();
ASSERT_EQ(fb0.actuators_size(), 7);
```

Build a command that asks for the same angles:

```cpp
for (int i = 0; i < 7; ++i) {
    cmd.add_actuators();
    cmd.mutable_actuators(i)->set_command_id(0);
    cmd.mutable_actuators(i)->set_position(fb0.actuators(i).position());
}
```

Switch to low-level mode and send the command 100 times:

```cpp
mode.set_servoing_mode(kc::Base::ServoingMode::LOW_LEVEL_SERVOING);
base.SetServoingMode(mode);

for (int k = 1; k <= 100; ++k) {
    cmd.set_frame_id(static_cast<uint32_t>(k));          // packet counter
    for (int i = 0; i < 7; ++i) {
        cmd.mutable_actuators(i)->set_command_id(static_cast<uint32_t>(k));
    }
    cyclic.Refresh(cmd);
}
```

Check that nothing moved:

```cpp
for (uint32_t i = 0; i < 7; ++i) {
    EXPECT_NEAR(kc::mock_control::true_position(i),
                fb0.actuators(static_cast<int>(i)).position(), 1e-9)
        << "joint " << i << " drifted during hold";
}
```

## What this test does not cover

- **Control.** There is no `ControlCycle`, no safety filter and no force in this test. Those are in `test_control_cycle.cpp` and `test_contact_mock.cpp`.
- **Angle wrapping on the way out.** The test sends back exactly what the mock reported. The real loop converts every command to 0–360 degrees first. That path is exercised by `test_contact_mock.cpp`, whose start pose has joints at negative angles.
- **The packet-counter check.** The test increases the counters, but the mock's check for a stale counter is off by default, so a missing increase would not fail here.
- **The real arm.** The mock's servo is a simple model. Passing here says the plumbing is consistent, not that the real arm will behave the same.
