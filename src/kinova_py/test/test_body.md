# test_body

Tests for `kinova_py.body.KinovaGen3Body`, the simulated Gen3 as a body backend: the compiled
chain under MuJoCo, one policy period per `step()`, the observation in physical units, and one
privileged record per cycle.

Setup: the `peg` fixture (`test/insertion_fixtures.py`), the socket 35 mm below the settled tip
and aligned with the tool, GIVEN = TRUE, no tool-offset error, kp drawn from a fixed seed.

The contract-level checks (layout, units, frames, sample timing) are not here: they belong to
the contract, as its body conformance test, which runs against this body.

## 1. `test_reset_and_one_step`

**Checks.** Reset returns a finite observation of `OBS_DIM` and one record. One step at
f_des = 2 N runs exactly `kPolicyPeriodCycles` cycles with no abort and no stop; the newest
wrench slot is the last cycle's wrench, and the two force channels are f_des and f_des − f_n
of that cycle, exactly.

**Does not prove.** Anything about contact: the step ends far above the socket.

## 2. `test_stop_callback_ends_the_step`

**Checks.** A stop callback that returns True on its fifth call ends the step after cycle 5,
with `stopped` set and no abort. This is how a task ends a step on success without the body
knowing the success rule.

## 3. `test_overlap_threshold_is_the_one_passed_in`

**Checks.** With the overlap threshold passed at reset set to −1 m, zero overlap already
exceeds it, so the first cycle aborts with `overlap`, even though the stop callback asks to
stop on that cycle: an abort wins over a stop, and the threshold is the task's, not a body
constant.
