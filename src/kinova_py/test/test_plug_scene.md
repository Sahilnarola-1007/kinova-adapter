# test_plug_scene — what each test checks, in plain words

File: `kinova_py/test/test_plug_scene.py`
Run with: `colcon test --packages-select kinova_py` (add `--build-base build_hw --install-base install_hw --test-result-base build_hw` for the hardware tree)

## Why these tests exist

`kinova_py.plug_scene.build_plug_scene` writes a new MuJoCo model for every episode. It takes
the arm from kinova_sim's `gen3.xml`, the MAE sensor from `tool_mae_handle.xml` without its
handle, and the scene settings from `wipe_scene.xml` without the block, then adds a holder,
and the plug and socket of the insertion object the task supplies. Assembling a model from pieces can go wrong without any load error:
a sensor element dropped or doubled, the plug hung outside the body the force sensor
measures, a tool offset that does not match where the tip really is, gravity parameters
that miss part of the load, or a contact stiffness that never reaches the contact. These
tests catch each of those.

## Setup

- Two fixed insertion objects from `test/insertion_fixtures.py`, written by hand with exact
  masses (kinova_py does not generate plugs; the task does):
  - `peg`: one 10 × 4 × 12 mm box peg on a 0.030 kg plug, in a hole 1 mm wider on each axis;
  - `pins`: two round pins 16 mm long and a 12 mm blade on a 0.051 kg plug, one square hole.
  The load, the prong count and the tool offset differ between the two.
- Every model is built twice: once with the socket out of reach to find where the plug tip
  is at the tool-down pose, then with the socket 35 mm below the tip along the tool axis,
  aligned with it, as an episode starts.
- Files are read from kinova_sim's installed `models/` directory; the scene goes to a pytest
  temporary directory.

| # | Test | One-line summary |
|---|------|------------------|
| 1 | `test_builds_with_one_sensor_site_and_tip` | The model loads, with one `ft_site`, one `tool_tip` and one force sensor |
| 2 | `test_tool_offset_matches_measured_tip` | The returned tool offset is where the tip really is |
| 3 | `test_free_space_reading_is_holder_and_plug_weight` | Held still in free space, the sensor reads the holder plus the plug |
| 4 | `test_ft_site_frame_equals_wipe_scene` | The sensor frame is where it is in the wipe scene |
| 5 | `test_gravity_params_are_holder_plus_plug` | `tool_gravity_params()` returns the holder plus the plug |
| 6 | `test_plug_mode_solref_is_applied_and_changes_the_press` | A stiffer plug-mode solref reaches every contact geom and gives a shallower press |

Tests 1–5 run once per fixture (2 runs each); test 6 runs once, on `peg`.

---

## 1. One sensor site, one tip, one force sensor

- **Checks:** the model loads; `ft_site` and `tool_tip` each appear once; there is exactly one
  force sensor, named `ft_force`, and it reads `ft_site`.
- **If it fails:** the handle's `tool_tip` was not dropped, the sensor declarations were lost
  or doubled when the wipe scene's content was carried over, or the model does not load.

## 2. Tool offset matches the measured tip

- **Checks:** at the tool-down pose, the distance from `pinch_site` (the tool-mounting face)
  to `tool_tip` equals the `tool_offset_z` the builder returned, within 1e-9 m.
- **Why:** the runner gives this offset to the kinematics, so the controller's idea of the
  tip has to be the tip the simulator moves.
- **If it fails:** the holder length, plug body length or seat depth is counted differently
  in the offset and in the model.

## 3. Free-space reading is the holder plus the plug

- **Checks:** the arm seeded at the tool-down pose and settled (`SimArm.settle()`), with no
  plug–socket contact, reads |F| = (0.080 kg + plug mass) × 9.81 within 1 %.
- **Why:** the force sensor measures the load on body `tool` and everything below it. If the
  holder or plug sat anywhere else, or the sensor housing were counted, this number would
  be off by that mass.
- **If it fails:** the plug load is outside body `tool`, a handle geom survived, or the
  socket touches the plug at the start pose.

## 4. ft_site frame equals the wipe scene's

- **Checks:** at three poses (the tool-down pose, all zeros, and one general pose), the
  `ft_site` position and rotation in the plug scene match those in `wipe_scene.xml`
  within 1e-12.
- **Why:** this is the proof that the sensor was carried over unchanged, so the
  sensor-to-tool mapping tested on the wipe scene holds here too.
- **If it fails:** a sensor element's position or axes changed in the copy, or the arm was
  altered while being inlined.

## 5. Gravity parameters are the holder plus the plug

- **Checks:** at the tool-down pose, `SimArm.tool_gravity_params()` returns:
  - a mass equal, within 1e-9 kg, to the sum of the holder and `plug_*` geom masses as
    written in the scene XML;
  - a CoG equal, within 1e-9 m, to the mass-weighted mean of those geoms' centres,
    measured from `ft_site` in TOOL axes;
  - a mass within 1e-7 kg of 0.080 kg + the fixture's plug mass.
- **Why:** a `GravityCompensator` built from these parameters must remove the weight the
  sensor actually reads, which is the whole load below `ft_site`, including the plug in
  its own child body.
- **Why two mass gates:** the 1e-9 gate is against the geoms as written in the XML; the
  1e-7 gate checks the specified load, and leaves room for a task that writes its geom
  masses with fewer digits.
- **If it fails:** the function counts only body `tool`, misses a descendant, or puts the
  CoG in the wrong frame or about the wrong origin.

## 6. Plug-mode solref is applied and changes the press

- **Setup:** the socket is placed so that, at the commanded tool-down pose, the plug face
  is 1 mm past the socket face, with the peg centred in its hole. The holder is a
  rigid geom inside body `tool`, so the only compliances are the arm's servos and the
  contact.
- **Checks:** the test runs twice, in a fresh `SimArm` each time: once at solref
  (11.5, 20), the wipe scene's calibrated value, and once at (46, 40), 4× the stiffness
  with the same damping ratio. Each run must show the following.
  - After `set_contact_solref`, every `plug_*` and `sock_*` geom carries
    (−stiffness, −damping), and `contact_solref()` returns the values written.
  - The arm holds the pose for 5000 steps and is then settled (‖qvel‖ < 1e-3 rad/s), with
    at least one plug–socket contact.
  - The deepest penetration at the stiffer setting is smaller.
- **Measured:** with 16 contacts and a summed normal force of about 35–36 N, the penetration
  is 0.234 mm soft and 0.095 mm stiff.
- **Why:** the plug contact has no explicit pair, so its stiffness lives on the geoms.
  Writing it on only one side would be mixed with the other side's value and change less
  than asked. The press shows that the written value reaches the contact.
- **If it fails:** `set_contact_solref` missed some geoms, or the press never reached the
  contact (it starts in contact, so that means the socket placement is wrong).
