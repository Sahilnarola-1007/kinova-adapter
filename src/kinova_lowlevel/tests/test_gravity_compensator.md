# test_gravity_compensator

## Goal

Prove that `GravityCompensator` removes exactly the tool's weight and the tare
bias from the measured wrench, at any tool orientation, and refuses bad input
instead of passing it on.

## Why

The compensated wrench is what `ControlCycle::step()` projects onto the contact
normal, and what the observation's wrench channels carry. A one-off tare is
right only at the pose where it was taken: tilting the tool moves its weight
between the sensor axes, mostly onto the force-controlled one. If the model
were wrong, the reflex would chase a force that is not there; if a NaN got
through, the force path would be corrupted rather than held.

## Sign convention the expected values assume

The expected values assume the sensor reports the tool's weight as **+z when
the tool points down**: the weight pulls the tool away from the flange. A
contact press pushes the tool toward the flange and reads **−z**, so the two
have opposite signs along tool z. These unit tests do not confirm that sign: a
model with the opposite sign would pass them all, because they generate their
raw readings from the same model. The simulated free-space test that rotates the
tool confirms it.

## How, in plain words

Tool mass 0.10 kg, g = 9.81 m/s², so the weight is 0.981 N. The CoG is
(0.01, −0.02, 0.0445) m from the sensor face, non-zero on every axis, so every
torque component depends on it.

1. **Tool down.** Weight (0, 0, +0.981) N, torque c × F = (−0.01962, −0.00981, 0) N·m.
2. **Tool horizontal** (tool +z along base +x, tool +x pointing down). Weight
   (+0.981, 0, 0) N, torque (0, 0.0436545, 0.01962) N·m.
3. **Oblique** (Rx(150°)·Ry(30°)). Weight −0.981·(√3/4, ½, −¾) N, torque c × F
   written out by component. Every axis carries load.
4. **Size of the weight.** 0.981 N at all three poses.
5. **Torque is c × F.** Checked by properties, not by re-running the formula:
   the torque is perpendicular to both c and F, its size is |c||F|·sin(angle),
   and with the CoG on the sensor face it is zero while the force is unchanged.
6. **Tare at one pose, compensate at another.** Raw readings are the exact model
   plus a constant offset (what a sensor zero at another pose leaves behind).
   Two samples symmetric about the offset are averaged, so the stored bias must
   equal the offset. At three other poses the output must be below 1e-9.
7. **Contact survives.** A press of −5 N plus a torque, added to the weight and
   the offset at an oblique pose, must come out unchanged.
8. **Joint-angle entry points.** At the 19 Oct hold pose, all zeros and one
   general pose, `tareAt`/`compensateAt` with q must give bit-for-bit the same
   bias and output as `tare`/`compensate` with the rotation of `computeFK(q)`.
9. **Constructor refusals.** Negative, NaN or infinite mass; NaN or infinite
   CoG; NaN, infinite, zero or negative g: each throws `std::invalid_argument`.
   A g of zero or below would turn the weight off or upward.
10. **Accessors.** `mass()` and `g()` return what the constructor was given;
    g is 9.81 m/s² when left out.
11. **Zero mass.** Allowed: the weight is zero and only the bias is removed.
12. **Compensate before tare.** Refused, with the output left as it was.
13. **Bad tare.** No samples, a NaN sample, a non-finite rotation or a
    non-finite joint angle: refused, and the bias from the last good tare stays.
14. **Bad compensate.** NaN raw wrench, non-finite rotation or non-finite joint
    angle: refused, with the output left as it was.

## If it fails

- Cases 1–4: the weight's direction or the rotation (R versus Rᵀ) changed.
- Case 5: the torque is no longer c × F, or its reference point moved.
- Cases 6–7: the bias is no longer mean − model, or is applied with the wrong sign.
- Case 8: the joint-angle path uses a different rotation than `computeFK`.
- Cases 9–14: a parameter check, an accessor or the tared flag changed.
