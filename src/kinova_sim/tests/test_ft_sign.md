# test_ft_sign — the ft_site → f_tool map

## What it is for

Establishes, by measurement, the one fixed map from MuJoCo's raw `ft_site` reading to the
`f_tool` that `ControlCycle::step()` expects: components in the **computeFK tool frame**,
**force ON the tool**, raw sign, **pressing → negative `f_tool.z`**.

That map is `sensorToTool()` in `include/kinova_sim/SensorToTool.hpp`. This file is the
evidence for it.

## The map, and why it has two factors

```
f_tool = -Rz(-90°) * F_site        t_tool = -Rz(-90°) * T_site
```

**Rz(−90°) — the sensor mount.** The MAE sensor is mounted rotated −90° about z relative to
the tool frame: sensor +x = tool −y, sensor +y = tool +x. The driver applies that rotation
to every packet before publishing, giving `fx_tool = fy_s`, `fy_tool = -fx_s`,
`fz_tool = fz_s`, same pattern on the torque. `ft_site` is declared in the sensor axes
rather than the tool axes, so the simulation exercises the same rotation the hardware does
instead of making it an identity that nothing tests.

**The negation — action/reaction.** MuJoCo's force sensor reports the force the *parent*
body exerts on the tool, which under a press opposes the external load on the tool.
Measured: tared reading +26.64 N along site z while the summed contact normal into the tool
was 26.64 N. The convention here is the external force *on* the tool, so the wrench is
negated once, in the sim adapter. This is **not** the sign flip on the force path — that one
stays `f_n = −(R_base_toolᵀ·z_task)·f_tool` inside `ControlCycle`, which this function feeds
a correctly-signed `f_tool` exactly as the hardware driver does.

The two factors are kept visibly separate so that a change to one does not look like a
change to the other.

## Why a press is not enough

A pure press is invariant under `Rz(any angle)`, so it can never detect a wrong mount
rotation. `SensorToToolMap.PressAloneCannotDetectAWrongMountRotation` states that as a test
rather than a comment, and the sideways and torque cases are what actually cover the
rotation. The mount direction itself is a hardware fact, confirmed by hand presses on the
arm; the site quat and `sensorToTool`'s rotation cancel, so no measurement in this file can
settle it.

## Everything is tared

MuJoCo's force sensor includes the weight of the whole subtree distal to the measuring
plane — measured, not assumed. Every reading here subtracts the free-space reading at the
same pose, which is how the real MAE is handled at bring-up too.

The free-space reading is itself a check on the model: `|F_free.z| = 0.979 N` is
`0.100 kg × 9.81`, the handle alone. The 0.225 kg sensor housing is absent from it, which is
the whole reason `ft_site` is owned by body `tool` and not by body `ft_sensor`.

## The tests

| Test | What it pins down |
|---|---|
| `SensorToToolMap.HardwareTableMapping` | Pure algebra, no MuJoCo. `sensorToTool` reproduces the hardware driver's mapping once the negation is accounted for, so the sim copy cannot drift from it. This is the one test that fails if only one side of the mount rotation is changed. |
| `SensorToToolMap.PressAloneCannotDetectAWrongMountRotation` | A press is `Rz`-invariant, so the press test below is not evidence about the rotation. |
| `FtSign.SiteFrameIsToolFrameTimesRzNeg90` | `R_ft_site == computeFK(q) · Rz(−90°)`. Measured **2.700e-06°** against a 0.01° gate. Checks the XML against the map's assumption. |
| `FtSign.NominalBlockClearanceIsTenMillimetres` | The scene's block z was derived from `tool_tip`; this guards the derivation, so a tool-geometry change that nobody re-derived fails here first. |
| `FtSign.GravitySagAtHoldIsReported` | The servo's steady-state droop: **4.248 mm**. Reported, never corrected. |
| `FtSign.PressGivesNegativeToolFzMatchingContactForce` | `f_tool.z < 0` and its magnitude against `mj_contactForce`, plus the realised contact stiffness. |
| `FtSign.SidewaysForceMapsToToolXThenY` | +5 N along tool +x then tool +y via `xfrc_applied` lands on the right tool-frame component with the right sign. |
| `FtSign.TorqueAboutToolZIsPositive` | +0.5 N·m about tool +z gives `t_tool.z > 0`. |

## Measured numbers

| Quantity | Measured | Gate |
|---|---|---|
| `ft_site` vs `computeFK(q)·Rz(−90°)` | 2.700e-06 ° | < 0.01 ° |
| `tool_tip` clearance above block | 0.010000 m | 0.010 ± 1e-4 |
| Gravity sag at hold | 4.248 mm | 0 < sag < 20 mm |
| Free-space `|F_free.z|` | 0.979 N | = handle mass only |
| Press `f_tool` | (−0.079, +1.443, **−18.676**) N | z < 0 |
| Summed contact normal | 18.731 N | — |
| Press magnitude agreement | **0.29 %** | < 1 %, and < 10 % |
| Settled `‖qvel‖` at press | 6.7e-05 rad/s | < 1e-03 |
| Effective contact stiffness | **7.070 N/mm** | 4–12 N/mm guard |
| +5 N along tool +x | (4.99790, −0.00018, 0.00781) N | ± 5 % |
| +5 N along tool +y | (0.00000, 4.99636, −0.03317) N | ± 5 % |
| +0.5 N·m about tool +z | (0.00011, 0.00509, 0.49997) N·m | z > 0, ± 5 % |

## Two things worth knowing before reading the numbers

**A press needs 5000 steps, not 500.** Measured 24.28 N at 500 steps against 21.33 N at
5000: the contact keeps yielding while the arm settles onto it. The free-space cases
converge in about 1000 (`‖qvel‖ ~1e-9`). The two cases therefore get different step budgets
and every run asserts convergence, because "steady press" is a precondition of the magnitude
comparison rather than something to hope for.

**The 1 mm commanded overlap is not 1 mm of penetration.** The servo droops 4.248 mm at this
pose, which is larger than the 10 mm clearance budget suggests, so the commanded 1 mm
overlap is really about 5 mm of approach, of which 2.64 mm ends up as penetration and the
rest as further arm deflection. The press therefore lands at ~18.7 N, well above the 5 N
hardware operating point, though below the 40 N overload latch. That is not a problem for a sign
and magnitude check, but the closed-loop runs need the number, because there the admittance
reflex is what regulates the force.

## If a sign comes out wrong

Do **not** flip a sign here, in `ControlCycle`, or in the driver. A wrong sign means a wrong
model or a wrong map; the numbers printed by each test are what identifies which. The same
rule applies to the gates: a failing gate is not a gate to widen.

## Running it

```bash
cd ~/kinova_learning/ros2_ws
colcon build --packages-select kinova_sim --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
./build/kinova_sim/test_ft_sign          # prints every measured number above
colcon test --packages-select kinova_sim
colcon test-result --test-result-base build/kinova_sim
```
