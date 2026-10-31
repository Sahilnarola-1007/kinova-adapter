# test_loop_rules

## Goal

Prove the two per-cycle action rules in `LoopConstants.hpp` do exactly what
the 1 kHz loop relies on, so every runner that calls them (the arm loop and the
simulation runner) gets the same behaviour.

## Why

Both rules sit between the policy's action and `ControlCycle::step()`. If the
gate zeroed motion while the tool is touching, the arm would stop wiping. If it
let motion through while the tool is in free space, the arm would slide through
the air. If the overload check missed a real overload, the arm would keep
pressing; if it fired on a bad reading, a run would unload for no reason.

## How, in plain words

1. **Gate, not touching.** Start from an action with every channel non-zero.
   After the gate, all five motion channels (vx, vy, wx, wy, wz) must be zero
   and the force request must be unchanged.
2. **Gate, touching.** Same action. Nothing may change, bit for bit.
3. **Overload, below the bound.** 1 N under `kForceOverloadN` must not trip.
4. **Overload, at the bound.** Exactly `kForceOverloadN` must not trip; the
   next representable value above it must. This pins the comparison as strictly
   greater, with no arbitrary margin.
5. **Overload, NaN.** Must not trip. A missing or stale force reaches this check
   as NaN.
6. **Overload, +infinity.** Must not trip. It is a sensor fault, not a measured
   force, and it is the one non-finite input a plain comparison would let
   through.

## If it fails

- Case 1 or 2: the gate's condition or its list of channels changed.
- Case 3 or 4: the bound or the comparison changed.
- Case 5 or 6: the finite check was removed from `overloadTripped`.
