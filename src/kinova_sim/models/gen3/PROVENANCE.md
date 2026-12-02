# PROVENANCE — Kinova Gen3 MJCF model

The vendored files in this directory came from MuJoCo Menagerie. `gen3.xml` has since been
edited in five places, recorded under [Edits](#edits); every other vendored file is still
byte-identical to the source commit. `wipe_scene.xml` and `tool_mae_handle.xml` are
project-authored and are not copies of anything.
`~/mujoco_menagerie` is read-only reference: edits are made here, to the copies.

## Source

| | |
|---|---|
| Repository | <https://github.com/google-deepmind/mujoco_menagerie.git> |
| Commit | `6da8b971844845de6ab27315aacc3a3fea4ddb8e` |
| Path in repo | `kinova_gen3/` |
| Model upstream | Derived by Menagerie from the Kinova `ros_kortex` URDF (`kortex_description/robots/gen3.xacro`) |
| Copied on | 24 Oct 2026 |
| Copied into | `kinova_sim/models/gen3/` |

## License

BSD 3-Clause, Copyright (c) 2018 Kinova inc. The full text is copied verbatim as `LICENSE`
beside this file and must stay with these model files.

## MuJoCo version

Pinned to **3.15.0** (`~/.mujoco/mujoco-3.15.0`, `mjVERSION_HEADER = 3015000`; Python `mujoco`
3.15.0 in the venv `~/venvs/kinova_sim`). `kinova_sim/CMakeLists.txt` reads `mjVERSION_HEADER`
out of `mujoco/mujoco.h` and fails at configure time on any other version: contact and solver
behaviour is not comparable across MuJoCo versions, so a mismatch would silently invalidate
every number measured against this model.

Menagerie's own requirement for this model is MuJoCo >= 2.3.3, which 3.15.0 satisfies.

## File hashes (SHA-256)

`upstream` is the hash at commit `6da8b97`; `current` is the file as it stands here. Only
`gen3.xml` differs — see [Edits](#edits).

| Source path (in repo) | Local path (from `kinova_sim/`) | upstream @ `6da8b97` | current |
|---|---|---|---|
| `kinova_gen3/gen3.xml` | `models/gen3/gen3.xml` | `7eb65b8238a649ee3d39d5826f27a091d2e6a6cbb53e179a006b2201dae64438` | `5f8a39b9f8ad901a9a86b1ae105f3f56bd12fd91b49a04fac07da6d95846308c` |
| `kinova_gen3/LICENSE` | `models/gen3/LICENSE` | `50ee431dbfbfcc53d976d3a5a2918e2fff4236f7f3c492d405e98a3f72106736` | unchanged |
| `kinova_gen3/assets/base_link.stl` | `models/gen3/assets/base_link.stl` | `3e38517e653d58f4160cfdcee34c9dea983d8b3ecb8f2c147444f58235335260` | unchanged |
| `kinova_gen3/assets/bracelet_no_vision_link.stl` | `models/gen3/assets/bracelet_no_vision_link.stl` | `5b2ec7dafbf6a3c9a2cac717d18132a8a1efd9fcb8f2c40d9c12c8ece7323ec8` | unchanged |
| `kinova_gen3/assets/bracelet_with_vision_link.stl` | `models/gen3/assets/bracelet_with_vision_link.stl` | `8bb05e420a88532b4eee3948a0047fb8e7f341c3e5cc971d54e97e2aaffcf878` | unchanged |
| `kinova_gen3/assets/forearm_link.stl` | `models/gen3/assets/forearm_link.stl` | `a00d96d2c7ec37e9fe4c5fb6d3fa2b4386dfd48fea5ac25632f4cb83b3505105` | unchanged |
| `kinova_gen3/assets/half_arm_1_link.stl` | `models/gen3/assets/half_arm_1_link.stl` | `8df461a71780d8e2d09104a507584424279d85173adf14867e359f7e58b3bba7` | unchanged |
| `kinova_gen3/assets/half_arm_2_link.stl` | `models/gen3/assets/half_arm_2_link.stl` | `8a9f38de21648804b3ab7076ec73726031f2ade7c95eb2541d070553e025407b` | unchanged |
| `kinova_gen3/assets/shoulder_link.stl` | `models/gen3/assets/shoulder_link.stl` | `a98e232e5197f09e9cd520e7a450c21bcec74bc49e2a19ce7cf86c5dc25f2e18` | unchanged |
| `kinova_gen3/assets/spherical_wrist_1_link.stl` | `models/gen3/assets/spherical_wrist_1_link.stl` | `0b97a5e3b2de535344f8e8d4176d77f0cdb3455b235f35430fa0413208856e66` | unchanged |
| `kinova_gen3/assets/spherical_wrist_2_link.stl` | `models/gen3/assets/spherical_wrist_2_link.stl` | `12271fb7d0ee78fb5642424cf5078be20f0476061e74203db964b674031ce879` | unchanged |

Two hash files sit beside this one, and they do different jobs:

```
sha256sum -c SHA256SUMS.upstream   # LICENSE + the 9 STLs: must be all-OK forever
sha256sum -c SHA256SUMS            # every vendored file as it stands now, gen3.xml included
```

`SHA256SUMS.upstream` is frozen and must never be regenerated — it is the guard that the
vendored binaries and the license text were never touched. `SHA256SUMS` is regenerated after
each intended edit to `gen3.xml`. `wipe_scene.xml` and `tool_mae_handle.xml` are in
neither: they are project-authored, not vendored. **The two hash files are what distinguishes
vendored from project-authored content in this directory — not the directory itself.**

`bracelet_no_vision_link.stl` is copied for completeness but is **not** referenced by
`gen3.xml`, which uses `bracelet_with_vision_link.stl`.

### Not copied

`gen3.png` (1.7 MB preview image), `README.md` and `CHANGELOG.md`.

### `wipe_scene.xml` — attribution and why it sits here

Project-authored, not a copy, so it carries no hash here. Its `statistic`, `visual` and `asset`
blocks and its floor and light are taken from Menagerie `kinova_gen3/scene.xml` @ `6da8b97`.
Its project-authored additions are recorded under
[Project-authored files](#wipe_scenexml--project-authored-additions).

It sits in this directory rather than in `models/` because it has to. When `<asset>` paths come
from an *included* file, MuJoCo 3.15.0 resolves them against that file's own directory and does
not apply `gen3.xml`'s `meshdir="assets"`; a scene in `models/` therefore looks for
`models/gen3/<mesh>.stl` and fails to load, with or without a `meshdir` of its own (verified
with three variants on 25 Oct 2026). All 99 Menagerie models place their scene beside the robot
XML for the same reason. The alternative — rewriting the eight mesh `file=` paths in `gen3.xml`
— is more divergence from upstream in exchange for a tidier directory, so it was rejected.
Menagerie licenses per model directory and that file sits in `kinova_gen3/`, so it is
attributed alongside the Kinova BSD-3 notice above rather than asserting which of the
repository's licenses governs it.

## Model facts

Read from the loaded model, not from the XML text. `upstream` is Menagerie at `6da8b97`.

| | upstream | current |
|---|---|---|
| `nq` / `nu` / `njnt` / `nkey` | 7 / 7 / 7 / 2 | unchanged — the tool adds no joint |
| `nbody` | 9 (world + 8 links) | **11** (+ `ft_sensor`, `tool`) (E4) |
| `jnt_range` j2 / j4 / j6 [rad] | ±2.24 / ±2.57 / ±2.09 | **±2.3015 / ±2.6300 / ±2.1496** (E1) |
| `jnt_limited` | `[0,1,0,1,0,1,0]` | unchanged — j1/j3/j5/j7 stay continuous |
| `actuator_ctrlrange` j2 / j4 / j6 | ±2.2497294 / ±2.5795966 / ±2.0996311 | **removed** (E2) |
| `actuator_ctrllimited` | `[0,1,0,1,0,1,0]` | **`[0,0,0,0,0,0,0]`** (E2) |
| `opt.timestep` [s] | 0.002 (MuJoCo default; no `timestep` attribute) | unchanged here — 0.001 is set in `../wipe_scene.xml` (E3) |
| `opt.integrator` | `implicitfast` | unchanged |
| `nexclude` | 0 | **1** (`base_link` ↔ `shoulder_link`) (E7) |

Unchanged throughout, and not to be treated as tuning knobs — these are Gen3 properties:

- Actuator gains `kp=2000 kv=100 forcerange=±105` (joints 1–4, class `large_actuator`) and
  `kp=500 kv=50 forcerange=±52` (joints 5–7, class `small_actuator`); `armature=0.1` on every
  joint; all inertials nominal.
- Site `pinch_site` on `bracelet_link` at `pos="0 0 -0.061525" quat="0 1 0 0"`. This coincides
  with Kinova's **interface module frame** (User Guide Table 94 row "7 (to interface)",
  Figure 84: 61.5 mm above actuator 7), i.e. `bracelet_link` + 0.10593 + 0.061525 m, which is
  the tool-mounting face that `computeFK` reports at `tool_offset_z = 0` — agreement within
  0.06 mm. It is therefore the correct comparison frame, and
  `tests/test_fk_agreement.cpp` uses it as such. It is not a separate grasp-only point.
- Keyframes `home` and `retract`.

## Edits

A change to comment text only, such as the scene file named in `gen3.xml`'s header comment,
is not an edit in this list: it regenerates `SHA256SUMS` and changes no model element.

### E1 — joint `range` on joints 2 / 4 / 6 widened

`±2.24 / ±2.57 / ±2.09` → `±2.3015 / ±2.6300 / ±2.1496` rad, i.e. the `SafetyBounds` limits
(`±2.2515 / ±2.5800 / ±2.0996`, `kinova_kinematics/SafetyFilter.hpp`) plus a **0.05 rad (2.86°)**
margin.

Upstream is *narrower* than `SafetyBounds`, so MuJoCo would refuse poses the project treats as
legal. The margin exists because `SafetyFilter` bounds `q_send`, not `q_meas`: `qpos` tracks
`q_send` with a measured gap of ~0.10° steady-state and ~0.66° startup peak, and `step1_loop`
aborts past `kGapAbortDeg = 1.5° = 0.0262 rad`, so 0.05 rad is ≈1.9× the largest gap any
surviving hardware run can show. On that basis the MuJoCo limit is **not expected to become the
active constraint**; it stays a backstop for a `SafetyFilter` bug rather than a second limit
enforcer. That argument depends on the gap abort applying in simulation too, which requires
`kGapAbortDeg` to live somewhere the sim runner reaches: the runner calls
`ControlCycle::step()` directly, not `step1_loop`. The sim gap is not yet measured, and the
closed-loop runs count joint-limit activations to confirm it stays a backstop.

Joints 1/3/5/7 deliberately keep no `range`: `SafetyBounds` uses the ±1e9 sentinel there, so a
MuJoCo limit on them would be a constraint with nothing above it.

Known cost: the sim now permits ~2.9° beyond the physical Gen3 stops (j4 to 150.7° against the
147.8° spec). Deliberate — this range models a software backstop, not the mechanical stop.

Separately, `SafetyBounds` j2 and j4 (2.2515, 2.5800) already exceeded the spec values Menagerie
encodes (2.2497294 = 128.9°, 2.5795966 = 147.8°) before this edit. That 4th-decimal delta
(≤0.0018 rad) is accepted and deliberate. Recorded here only so the numbers are traceable.

### E2 — `ctrlrange` removed from the joint 2 / 4 / 6 actuators

Removed `±2.2497294058206907`, `±2.5795966344476193`, `±2.0996310901491784`. Those were the only
three; the joint 1/3/5/7 actuators never had one. With the attribute gone, `ctrllimited`
resolves to false on all seven.

Two reasons. First, the upstream values are narrower than `SafetyBounds` on j2 and j4, so MuJoCo
silently clamps legal `q_send` by up to 0.0018 rad. Second, any clamp breaks commanded-anchored
integration: `ControlCycle` keeps accumulating `q_send += qdot·dt` and never re-anchors to
`q_meas`, so a clamped `ctrl` makes the controller's anchor and the servo's target diverge
permanently rather than transiently.

The real firmware enforces no joint limit in low-level servoing, so the sim must not either —
[VENDOR — Kinova support, written answer 4 Oct 2026]: "Joint limits is a high level control
feature that won't be applied in low level."

### E3 — no timestep edit to this file

`opt.timestep` stays at MuJoCo's 0.002 s default in `gen3.xml`, and the project's 0.001 s is set
in `wipe_scene.xml` beside it instead. 0.001 s is the control-loop period (`kDtS` in
`kinova_lowlevel`), a property of the harness and not of the arm; keeping it out of the robot
description lets a second arm be dropped into the same scene for the portability study without
the rate being copied into its XML. Recorded here because loading `gen3.xml` **alone** therefore
runs at 0.002 s — the header comment in that file says so too.

### E4 — one `<include>` inside `bracelet_link` mounting the tool

Added, immediately after `pinch_site`:

```xml
<include file="tool_mae_handle.xml"/>
```

This is the only structural change to the arm, and it is forced. MJCF inserts an include's
children at the include **site**, and a body cannot be reopened by name from a later file
(verified: a second `<body name="…">` in the scene fails with `repeated name '…' in body`).
So nothing outside this element can become a child of `bracelet_link`, and a scene-level
include cannot mount the tool at all.
The alternative was to inline the whole tool into this vendored file; one include line is far
less divergence, and it keeps every project-authored value in `tool_mae_handle.xml`.

Consequence to know: the force/torque sensors and the block are in `wipe_scene.xml`, not
in `tool_mae_handle.xml`, because an include at a body position can only carry body-level
elements. Loading `gen3.xml` alone therefore gives the arm **with** the tool but **without**
sensor output, on top of the 0.002 s timestep noted in E3.

### E5 — where the MuJoCo force sensor measures, measured not assumed

Recorded here because the intuitive rule — "the housing mass sits on the flange side of
`ft_site`, so the sensor does not weigh itself" — is false, and the correct rule decides which
body must own the site.

A MuJoCo force sensor measures the interaction between the body that **owns** the site and that
body's **parent**. The site's position *inside* the owning body changes nothing. Measured with
this exact geometry (housing 0.225 kg, handle 0.100 kg), site placed at three heights inside
the same body:

```
site z=0.000  force=[0. 0. 3.18825]
site z=0.028  force=[0. 0. 3.18825]
site z=0.100  force=[0. 0. 3.18825]
(0.225 + 0.100) kg x 9.81 = 3.1883 N
```

Identical, and equal to the **combined** mass. Hence `ft_site` is owned by body **`tool`**,
not by body `ft_sensor`, so the reading is the load
distal to the measuring plane — what the real MAE reports. Confirmed in the final model: the
free-space reading is 0.979 N = 0.100 kg x 9.81, the handle alone, with the housing absent.

Two further measured facts about this sensor, from the MuJoCo 3.15.0 XML reference
(`sensor/force`) plus direct measurement:

- The reading is expressed in the **site's own axes**, and it includes contacts *and*
  `xfrc_applied` perturbations *and* the weight of the whole distal subtree. Everything is
  therefore tared against a free-space reading at the same pose.
- The sign is the load the **parent** carries, which under a press **opposes** the load on the
  tool: tared reading +26.63951 N along site z while the summed contact normal into the tool
  was 26.63951 N. This is the whole reason for the negation in E6.

Unrelated but found the same way, and worth having written down: MuJoCo **filters contacts
between two bodies that are both welded to the world**. The arm has joints so the real scene is
unaffected, but a press probe against a jointless body silently reports `ncon = 0` rather than
failing.

### E6 — the raw reading → `f_tool` map

`sensorToTool()` in `kinova_sim/include/kinova_sim/SensorToTool.hpp`:

```
f_tool = -Rz(-90°) * F_site        t_tool = -Rz(-90°) * T_site
```

Two factors, each with its own evidence:

- **Rz(−90°)** is the sensor mount. The MAE sensor is mounted rotated −90° about z relative to
  the tool frame: sensor +x = tool −y, sensor +y = tool +x. `ft_site` is declared
  `quat="0.70711 0 0 -0.70711"`, i.e. in those sensor axes, so the raw sim reading sits in the
  same axes as the raw hardware packet and the sim exercises the same rotation the hardware
  does. Undoing it gives `fx_tool = fy_s`, `fy_tool = -fx_s`, `fz_tool = fz_s`, same pattern on
  the torque — the hardware driver's own mapping. Declaring `ft_site` in tool axes instead
  would have made this rotation an identity that nothing tests.
- **The negation** converts MuJoCo's reading, the force the parent body exerts on the tool, into
  the external force acting on the tool. See E5 for the measurement.

The hardware driver is the single implementation of the rotation for the real sensor; the sim's
copy is pinned to the same mapping by `SensorToToolMap.HardwareTableMapping` in
`tests/test_ft_sign.cpp`, so the two cannot drift apart silently.

Verified (`tests/test_ft_sign.md` has the full table): a settled press gives `f_tool` =
(−0.079, +1.443, **−18.676**) N against a summed contact normal of 18.731 N — **0.29 %**. A
pure press cannot test the rotation (it is `Rz`-invariant), so +5 N along tool +x and +y and
+0.5 N·m about tool +z are tested separately and land within 0.07 %.

### E7 — contact exclude between `base_link` and `shoulder_link`

Added, after `</worldbody>`:

```xml
<contact>
  <exclude name="base_shoulder" body1="base_link" body2="shoulder_link"/>
</contact>
```

Upstream, the two meshes overlap by 12.045 mm, and MuJoCo keeps them in permanent contact:
4 points of about 1.79e6 N normal force each, at every pose tried, in both `wipe_scene.xml` and the
plug scene. MuJoCo filters contacts between a parent and a child body "unless the parent is
the world body" (MuJoCo documentation, Computation → Collision detection → Filtering), and
bodies welded together count as one body for that test. `base_link` has no joint, so it is
welded to the world (`body_weldid = 0`), and the parent of `shoulder_link` is therefore the
world for the filter. `filterparent` is enabled, so the flag is not the cause.

`<exclude>` names bodies, not geoms ("Collisions between any geom defined in the first body
and any geom defined in the second body are excluded", XML reference, `contact/exclude`), so
it removes exactly this pair and nothing else. With it, no contact remains between any two
bodies of the arm at the settled tool-down pose.

## Project-authored files

### `tool_mae_handle.xml` — the tool

Not a copy of anything, so it carries no hash here. Included from `gen3.xml` inside
`bracelet_link` (E4). `ft_sensor`'s own `pos`/`quat` are copied from `pinch_site`, so every
value inside it is in the **computeFK tool frame**, `+z` away from the flange.

| Value | Source |
|---|---|
| `ft_sensor` at `pos="0 0 -0.061525" quat="0 1 0 0"` | `pinch_site` in `gen3.xml`. The computeFK frame-7 → `pinch_site` rotation is identity to 12 decimals |
| Sensor housing Ø63 mm × 28 mm, flange face at z = 0 | [SOURCE: physical hardware] |
| Sensor housing mass 0.225 kg | [SOURCE: physical hardware] |
| `ft_site` at z = 0.028 m, owned by body `tool` | sensor's tool-side face [SPEC — MAE support] torque is reported about the sensor's tool-side face, which is ft_site; owning body per E5 |
| `ft_site` `quat="0.70711 0 0 -0.70711"` = Rz(−90°) | the MAE sensor mount: sensor +x = tool −y, sensor +y = tool +x; see E6 |
| Handle base disk Ø63 mm × 10 mm (z 0.028–0.038) | [SOURCE: physical hardware] |
| Bar capsule radius 0.015 m, 0.150 m overall, axis along tool **+x** | [SOURCE: physical hardware]. MuJoCo capsule `size` is the half-length of the cylindrical section, so 0.060 + 2 × 0.015 = 0.150 overall |
| Bar centre z = 0.098 m → outer surface z = 0.113 m | 28 mm sensor + 85 mm handle = the measured 0.113 m flange-to-tip, which is also `KinovaKinematics`' default `tool_offset_z` |
| `tool_tip` site at z = 0.113 m | the bar's outer surface at its midpoint |
| Handle total mass 0.100 kg | **[PLACEHOLDER — measure the real handle.]** The split across the four geoms (0.030 disk, 0.050 bar, 0.010 per leg) is a guess; neither the total nor the distribution is measured |
| Legs: thin boxes, `contype`/`conaffinity` 0 | [SOURCE: physical hardware] — visual and mass only; exact shape not critical |

Only the bar collides; housing, disk and legs carry `contype`/`conaffinity` 0, so a stray
housing-to-workpiece collision cannot quietly add to the measured contact force.

The bar axis is **perpendicular to the wipe**, which is a claim and so was checked:
`computeFK` at the 19 Oct tool-down pose gives `|x_tool · y_base| = 0.999990` and
`|y_tool · x_base| = 0.997578`, and the wipe runs along base +x.
`z_tool · z_base = −0.997567` confirms tool-down.

### `wipe_scene.xml` — project-authored additions

- `<sensor>`: `<force>` and `<torque>` on `ft_site`. They live here rather than in
  `tool_mae_handle.xml` only because of E4's include-position constraint.
- `block`: a fixed (jointless) box, 0.30 × 0.30 m footprint, rising from the floor to a top
  surface **10 mm below `tool_tip`** at the 19 Oct tool-down pose. Not hand-placed:
  `tool_tip`'s world position at that pose was read from `mj_kinematics` as
  (0.476568, 0.026156, 0.213408) m, which agrees with `computeFK` at
  `tool_offset_z = 0.113` to **0.37 mm** — the systematic FK-agreement residual from Table 94's 0.1 mm
  link-length rounding. `test_ft_sign` re-checks the 10 mm clearance so a stale value fails
  rather than drifts.
- `<contact><pair name="bar_block" … solref="-11.5 -20" solimp="0.99 0.99 0.001">`:
  the workpiece contact stiffness, ~7 N/mm, matching the measured rigid surface [INFERRED].
  An **environment** property, which may be set; no robot, servo or inertial parameter was
  touched to reach it.

  An explicit `<pair>` rather than `solref` on the block geom, because MuJoCo **mixes** the two
  geoms' `solref` for a dynamically generated contact. Measured:
  `solref="-7000 -100"` on the block alone with the bar left at the default (0.02, 1) gave
  **415 N/mm**, and setting both geoms gave **2402 N/mm**. A pair bypasses mixing so one place
  owns the number.

  Even then, `solref`'s negative form is (−stiffness, −damping) in the solver's reference
  acceleration, not a spring constant in N/m: `solimp`'s impedance and the arm's own compliance
  re-scale it. So the value is calibrated against the quantity actually claimed — effective
  stiffness = tared `|f_tool.z|` / penetration at the settled press operating point. Measured:
  `-10` → 6.15, **`-11.5` → 7.03**, `-13` → 7.89 N/mm. Monotonic and shallow, so this is a
  calibration of an environment property to its measured value, not a fit to any force trace.
  [ORDER-OF-MAGNITUDE, to be randomised later over 0.5–7 N/mm.]

### Sim behaviour the closed-loop runs need

Measured on this model and not corrected — the servo gains are Menagerie's, and servo stiffness
is to be randomised later, never fitted:

- **Gravity sag 4.248 mm** at the 19 Oct hold pose: the position servos hold `q` with a
  steady-state error, so `tool_tip` sits 4.248 mm below where the commanded pose puts it. That
  is larger than the 10 mm clearance budget suggests, so a "1 mm commanded overlap" is really
  ~5 mm of approach, of which 2.64 mm becomes penetration.
- Consequently the open-loop press settles at **~18.7 N**, above `f_n_max` (15 N), though
  below the 40 N overload latch. Harmless for a sign and magnitude check, but under closed-loop control it
  is the admittance reflex that must regulate this down to the 5 N operating point.
- **A press needs ~5000 steps to settle, not 500**: measured 24.28 N at 500 against 21.33 N at
  5000, because the contact keeps yielding while the arm settles onto it. Free-space cases
  converge in about 1000. `test_ft_sign` asserts convergence rather than assuming it.
