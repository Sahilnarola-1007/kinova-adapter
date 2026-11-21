# test_force_mailbox

## Goal

Prove that `ForceMailbox` hands the newest wrench sample (force and torque)
from the ROS helper thread to the 1 kHz loop **without ever mixing two
samples**, and without the loop ever waiting.

## Why

The two threads run at the same time. If the loop reads while the helper is
halfway through writing, a broken mailbox would give a force vector that
never existed, for example Fx and Fy from sample k and Fz from sample k+1, or
the force from one sample and the torque from the next.
This kind of bug is rare and random. It might happen once every few minutes,
or never during a short test, so an ordinary "write once, read once" test
cannot catch it.

## How, in plain words

1. **The simple cases first.**
   - An empty mailbox must refuse to give a value.
   - After one write, the read must return exactly what was written, with six
     different force and torque values, so a value in the wrong field shows.
   - After two writes, the read must return the newer one.
   - Reading twice with no new write must return the same write count, so the
     loop can tell "no new sample" apart from "new sample".
2. **The stress test.** One thread writes over and over. Write number k puts
   the value k into Fx, Fy, Fz, Tx, Ty, Tz and the timestamp, then the writer
   pauses for a short, varying moment. At the same time a second thread reads
   as fast as it can, until it has collected 200 000 clean reads (time limit:
   10 s). Every clean read must have all seven values equal to each other
   **and** equal to the write count. A mixed read would show something like (5, 5, 4), and the
   test counts it as torn. The write count must also never go backwards.

   Why the pause: with no gap at all between writes, every read overlaps a
   write and is (correctly) rejected, so the test would never see a clean read.
   The real writer writes about once per millisecond. The varying pause gives a
   mix of reads that overlap a write and reads that do not.
3. **ThreadSanitizer (TSan).** Run the same test once more in a build where
   the compiler adds a watchdog to every memory access. TSan reports any
   memory that two threads touch without proper synchronisation, even if the
   values happened to come out right on this run.

The two checks catch different mistakes:

| Mistake | Stress test | TSan |
|---|---|---|
| Reader forgets to check that `seq` did not change | catches it (torn reads) | may not |
| A field is a plain `double` instead of `std::atomic<double>` | may not on x86 | catches it ("data race") |

Both were verified by deliberately breaking the mailbox in each of these two
ways and confirming that the test fails.

## How, in code

- `ReadBeforeAnyWriteFails`: a negative test. `read()` returns `false` and
  leaves `out` untouched.
- `ReadReturnsLastWriteExactly`, `NewerWriteReplacesOlder`: exact `EXPECT_EQ`
  on doubles is correct here, because values are copied, never computed.
- `RepeatedReadWithoutWriteRepeatsCount`: two reads give the same `count`.
- `ConcurrentReadsAreNeverTorn`: a `std::thread` writer keeps writing, with
  a pause of `k % kMaxSpin` spin iterations after write k, until the reader
  sets `reader_done`. The reader reads until it has `kTargetGoodReads` clean
  reads or hits `kStressTimeLimit`. Torn reads and backward counts must both
  be 0, and the reader must reach the target. After `join()`, a final read
  must return the writer's last write. The number of good and rejected reads is
  recorded in the test XML.

## Running it

Normal build, in your usual mock tree:

```
colcon build --packages-select kinova_lowlevel
colcon test  --packages-select kinova_lowlevel --ctest-args -R test_force_mailbox
colcon test-result --verbose
```

ThreadSanitizer, in its own tree. Only this one test target gets TSan, so the
rest of the package is unaffected. The TSan tree holds only this package, so
source the mock tree's `install/setup.bash` first: it supplies
kinova_kinematics and kinova_wrapper.

```
source install/setup.bash
colcon build --packages-select kinova_lowlevel \
  --build-base build_tsan --install-base install_tsan \
  --cmake-args -DENABLE_TSAN=ON
colcon test --packages-select kinova_lowlevel \
  --build-base build_tsan --install-base install_tsan \
  --test-result-base build_tsan \
  --ctest-args -R test_force_mailbox
colcon test-result --test-result-base build_tsan --verbose
```

**Pass:** every test passes in `colcon test-result`, and the output contains no line starting with
`WARNING: ThreadSanitizer`. When TSan finds a race it also makes the test
exit with a failure code, so `colcon test` reports it as failed.

**Startup abort is not a race.** On kernels with high address-space
randomisation, the TSan binary can stop before any test runs with
`FATAL: ThreadSanitizer: unexpected memory mapping` (exit code 66). That is
TSan failing to set up its memory layout, not a finding. Run the binary with
randomisation turned off for that process:

```
setarch -R build_tsan/kinova_lowlevel/test_force_mailbox
```

## Limits

- This tests the mailbox on its own. It does not test the ROS subscription or
  the real sensor; the hand-press run on hardware covers those.
- Passing on x86 does not prove correctness on every CPU. The acquire/release
  ordering is what makes it correct by the C++ rules, and TSan checks that
  ordering, not just the outcome on this machine.
