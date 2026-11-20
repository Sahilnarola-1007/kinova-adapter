"""SimArm against the C++ measurements of the same scene: the two paths must agree.

The reference values were measured by the C++ force-sign tests on insertion_scene.xml
at the tool-down hold pose, free space, after the same settle. A difference beyond
the gates means the Python path holds or reads the arm differently from the C++ one.
"""

import math
import os

import numpy as np
import pytest

import kinova_py as kp
from kinova_py.sim_arm import NUM_JOINTS, SETTLED_QVEL, SimArm

SCENE = os.path.join(os.environ['KINOVA_SIM_MODELS_DIR'], 'gen3', 'insertion_scene.xml')

# Tool-down hold pose, signed degrees, converted to radians.
TOOL_DOWN_DEG = [-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99]
TOOL_DOWN_RAD = [math.radians(d) for d in TOOL_DOWN_DEG]

# C++ reference values, world frame [m] and computeFK TOOL frame [N].
HELD_TIP_Z_M = 0.209160
COMMANDED_TIP_Z_M = 0.213408
SAG_M = 0.004248
FREE_F_TOOL_N = np.array([0.00501, -0.05825, 0.97926])

POSITION_GATE_M = 1e-5   # 0.01 mm
FORCE_GATE_N = 0.01

HOLD_STEPS = 1000

# Reset tests. The ramp lowers the tool into the block through joint 2, so the first run
# ends in contact with a live warm start, which is what reset() has to clear.
RAMP_J2_RAD = 0.015
RAMP_STEPS = 1000
RAMP_HOLD_STEPS = 1000
# The chain run reaches first contact near cycle 2850 and closes the contact switch near
# 2900, so 3500 cycles end with the reflex pressing.
CHAIN_STEPS = 3500
CHAIN_F_DES_N = 5.0
# Taught horizontal surface: columns are task x, y, z in base axes; task z = base -z.
R_BASE_SURFACE = np.array([[1.0,  0.0,  0.0],
                           [0.0, -1.0,  0.0],
                           [0.0,  0.0, -1.0]])

# Torque tests. The gate is test_ft_sign's kSidewaysTolFrac, copied because it lives in a
# .cpp: every tared t_tool component must land within this fraction of |expected|, so a
# torque on the wrong axis or with the wrong sign fails.
WRENCH_TOL_FRAC = 0.05
TOOL_TORQUE_NM = 0.5
WRENCH_LOAD_STEPS = 2000
TOOL_TIP_FROM_FT_SITE_M = 0.085   # tool z [m]; tool_tip sits this far beyond ft_site


@pytest.fixture
def settled_arm():
    arm = SimArm(SCENE)
    arm.seed(TOOL_DOWN_RAD)
    arm.settle()
    return arm


def commanded_tip_z():
    """tool_tip world z at exactly the commanded pose: seed() alone, no step, so no sag."""
    arm = SimArm(SCENE)
    arm.seed(TOOL_DOWN_RAD)
    return float(arm.data.site_xpos[arm.tool_tip_site_id][2])


def test_held_tip_z_matches_cpp(settled_arm):
    z = float(settled_arm.data.site_xpos[settled_arm.tool_tip_site_id][2])
    print(f'held tool_tip z = {z:.9f} m, diff {(z - HELD_TIP_Z_M) * 1e3:+.6f} mm')
    assert abs(z - HELD_TIP_Z_M) < POSITION_GATE_M


def test_commanded_tip_z_and_sag_match_cpp(settled_arm):
    z_cmd = commanded_tip_z()
    z_held = float(settled_arm.data.site_xpos[settled_arm.tool_tip_site_id][2])
    sag = z_cmd - z_held
    print(f'commanded tool_tip z = {z_cmd:.9f} m, diff {(z_cmd - COMMANDED_TIP_Z_M) * 1e3:+.6f} mm')
    print(f'sag = {sag * 1e3:.6f} mm, diff {(sag - SAG_M) * 1e3:+.6f} mm')
    assert abs(z_cmd - COMMANDED_TIP_Z_M) < POSITION_GATE_M
    assert abs(sag - SAG_M) < POSITION_GATE_M


def test_free_space_f_tool_matches_cpp_tare(settled_arm):
    _, f_tool = settled_arm.read()
    print(f'free f_tool = {f_tool} N, diff {f_tool - FREE_F_TOOL_N} N')
    assert np.all(np.abs(f_tool - FREE_F_TOOL_N) < FORCE_GATE_N)


def test_holding_the_seeded_pose_stays_finite_and_quiet(settled_arm):
    worst = 0.0
    for _ in range(HOLD_STEPS):
        q_rad, f_tool = settled_arm.step(TOOL_DOWN_RAD)
        assert np.all(np.isfinite(q_rad))
        assert np.all(np.isfinite(f_tool))
        worst = max(worst, settled_arm.qvel_norm())
        assert settled_arm.qvel_norm() < SETTLED_QVEL
    print(f'max ||qvel|| over {HOLD_STEPS} steps = {worst:.3e} rad/s')


def test_settled_hold_pose_has_no_bar_block_contact(settled_arm):
    # The scene places the block below the sagged tip, so the free-space tare is contact-free.
    assert settled_arm.contact_summary() == (0, 0.0, 0.0)


def test_contact_solref_round_trips_in_direct_form():
    arm = SimArm(SCENE)
    arm.set_contact_solref(2.5, 9.0)

    assert arm.contact_solref() == (2.5, 9.0)
    assert list(arm.model.pair('bar_block').solref) == [-2.5, -9.0]


def wrap_pi(a):
    """Angle [rad] to (-pi, pi], the form ControlCycle.step() expects."""
    w = math.fmod(a, 2.0 * math.pi)
    if w < 0.0:
        w += 2.0 * math.pi
    return w - 2.0 * math.pi if w > math.pi else w


def ramp_press_trace(arm):
    """(q, f_tool) of every step() while joint 2 ramps the tool into the block, then holds."""
    trace = []
    for k in range(RAMP_STEPS + RAMP_HOLD_STEPS):
        q_send = list(TOOL_DOWN_RAD)
        q_send[1] += RAMP_J2_RAD * min(k + 1, RAMP_STEPS) / RAMP_STEPS
        q_rad, f_tool = arm.step(q_send)
        trace.append(np.concatenate([q_rad, f_tool]))
    return np.array(trace)


def chain_approach_trace(arm):
    """(q, f_tool) of every step() with a fresh ControlCycle driving the approach, and
    whether the contact switch closed. Same per-cycle order as the surface runner."""
    _, tare = arm.read()
    cycle = kp.ControlCycle(TOOL_DOWN_RAD, kp.SafetyBounds(),
                            kp.kDefaultLambda, kp.kDefaultToolOffsetZ)
    cycle.setTaskFrame(R_BASE_SURFACE)
    q_send = list(TOOL_DOWN_RAD)
    trace = []
    touched = False
    for _ in range(CHAIN_STEPS):
        q_rad, f_raw = arm.step(q_send)
        trace.append(np.concatenate([q_rad, f_raw]))
        action = kp.Action()
        action.f_des = CHAIN_F_DES_N
        kp.gateTangentialChannels(action, cycle.inContact())
        r = cycle.step([wrap_pi(q) for q in q_rad], action, f_raw - tare, kp.kDtS)
        touched = touched or r.in_contact
        if r.ik_ok and not math.isnan(r.w):
            q_send = list(r.q_send)
    return np.array(trace), touched


def test_reset_reproduces_a_ramp_press_bit_for_bit():
    arm = SimArm(SCENE)
    arm.seed(TOOL_DOWN_RAD)
    arm.settle()
    first = ramp_press_trace(arm)
    contacts_at_end = arm.contact_summary()[0]

    arm.reset(TOOL_DOWN_RAD)
    second = ramp_press_trace(arm)

    peak = float(np.max(np.linalg.norm(first[:, NUM_JOINTS:], axis=1)))
    print(f'ramp press: peak |f_tool| {peak:.3f} N, bar/block contacts at the end {contacts_at_end}')
    assert np.all(np.isfinite(first))
    assert np.all(np.isfinite(second))
    assert contacts_at_end > 0
    assert np.array_equal(first, second)


def test_reset_reproduces_a_control_cycle_approach_bit_for_bit():
    arm = SimArm(SCENE)
    arm.seed(TOOL_DOWN_RAD)
    arm.settle()
    first, first_touched = chain_approach_trace(arm)

    arm.reset(TOOL_DOWN_RAD)
    second, second_touched = chain_approach_trace(arm)

    assert first_touched
    assert second_touched
    assert np.array_equal(first, second)


def test_contact_solref_persists_across_reset():
    arm = SimArm(SCENE)
    arm.set_contact_solref(2.5, 9.0)
    arm.reset(TOOL_DOWN_RAD)

    assert arm.contact_solref() == (2.5, 9.0)


def tool_rotation(arm):
    """Tool axes in world, from body `tool` rather than ft_site's quat, so the Rz(-90 deg)
    inside sensorToTool cannot cancel against the same rotation used to build the load."""
    return arm.data.xmat[arm.model.body('tool').id].reshape(3, 3)


def tared_loaded_wrench(arm, f_tool_n, r_tool_m, t_tool_nm):
    """Tared (f_tool [N], t_tool [N.m]) after holding a load on body `tool`: force f_tool_n
    at point r_tool_m from ft_site, plus a pure torque t_tool_nm, all in the TOOL frame.

    xfrc_applied acts at the body's centre of mass, so the force's moment about that point
    goes into its torque half. qfrc_applied cannot stand in: it is a joint-space force and
    never reaches the body wrench the sensor reads."""
    arm.reset(TOOL_DOWN_RAD)
    _, f_free, t_free = arm.read_wrench()
    tool = arm.model.body('tool').id
    site = arm.model.site('ft_site').id
    for _ in range(WRENCH_LOAD_STEPS):
        R = tool_rotation(arm)
        p_world = arm.data.site_xpos[site] + R @ r_tool_m
        f_world = R @ f_tool_n
        arm.data.xfrc_applied[tool, :3] = f_world
        arm.data.xfrc_applied[tool, 3:] = (R @ t_tool_nm
                                           + np.cross(p_world - arm.data.xipos[tool], f_world))
        arm.step_wrench(TOOL_DOWN_RAD)
    _, f_tool, t_tool = arm.read_wrench()
    return f_tool - f_free, t_tool - t_free


@pytest.mark.parametrize('axis', [0, 1, 2])
def test_pure_torque_about_each_tool_axis_reads_back(axis):
    expected = np.zeros(3)
    expected[axis] = TOOL_TORQUE_NM
    arm = SimArm(SCENE)
    _, t_tool = tared_loaded_wrench(arm, np.zeros(3), np.zeros(3), expected)
    print(f'+{TOOL_TORQUE_NM} N.m about tool axis {axis}: tared t_tool {t_tool} N.m')
    assert np.all(np.abs(t_tool - expected) < WRENCH_TOL_FRAC * TOOL_TORQUE_NM)


@pytest.mark.parametrize('f_tool_n, r_tool_m', [
    ([5.0, 0.0, 0.0], [0.0, 0.0, TOOL_TIP_FROM_FT_SITE_M]),
    ([0.0, 5.0, 0.0], [0.0, 0.0, TOOL_TIP_FROM_FT_SITE_M]),
    ([2.0, -3.0, -4.0], [-0.04, 0.02, 0.07]),
])
def test_offset_force_reads_back_as_r_cross_f_about_ft_site(f_tool_n, r_tool_m):
    f_tool_n = np.array(f_tool_n)
    r_tool_m = np.array(r_tool_m)
    expected = np.cross(r_tool_m, f_tool_n)
    arm = SimArm(SCENE)
    _, t_tool = tared_loaded_wrench(arm, f_tool_n, r_tool_m, np.zeros(3))
    print(f'F {f_tool_n} N at r {r_tool_m} m: tared t_tool {t_tool} N.m, r x F {expected}')
    assert np.all(np.abs(t_tool - expected) < WRENCH_TOL_FRAC * np.linalg.norm(expected))


def test_torque_stays_finite_through_a_reset():
    arm = SimArm(SCENE)
    arm.seed(TOOL_DOWN_RAD)
    arm.settle()
    pressed = []
    for k in range(RAMP_STEPS + RAMP_HOLD_STEPS):
        q_send = list(TOOL_DOWN_RAD)
        q_send[1] += RAMP_J2_RAD * min(k + 1, RAMP_STEPS) / RAMP_STEPS
        pressed.append(arm.step_wrench(q_send)[2])

    arm.reset(TOOL_DOWN_RAD)
    held = [arm.step_wrench(TOOL_DOWN_RAD)[2] for _ in range(HOLD_STEPS)]

    assert np.all(np.isfinite(pressed))
    assert np.all(np.isfinite(held))


# Gravity compensation in free space: one tare at the hold pose, then other orientations,
# each reached by seed() and held until still. Joint offsets [deg] from the hold pose; the
# tilt in each name is the angle between tool +z and world -z, measured.
GRAVITY_POSES = [
    ('tool down, the tare pose', {}),
    ('tool down, spun 90 deg about tool z', {6: 90.0}),
    ('tool horizontal, 93 deg', {5: 90.0}),
    ('oblique, 48 deg, spun 90 deg', {5: 45.0, 6: 90.0}),
    ('oblique, 49 deg, sideways', {4: 60.0}),
    ('oblique, 71 deg, sideways', {4: -90.0}),
    ('tool pointing up, 123 deg', {3: 30.0, 5: 90.0}),
]
GRAVITY_F_GATE_N = 0.02
GRAVITY_TAU_GATE_NM = 0.002
STILL_STEPS = 200          # 200 ms: every step must stay below SETTLED_QVEL before the reading
HORIZONTAL_MAX_SIN = math.sin(math.radians(5.0))


def tool_contacts(arm):
    """Contacts touching body `tool` or `ft_sensor`. The vendored arm keeps a base/shoulder
    contact at every pose, which is proximal to the sensor and so is not counted."""
    ids = {arm.model.body('tool').id, arm.model.body('ft_sensor').id}
    return sum(1 for i in range(arm.data.ncon)
               if {int(arm.model.geom_bodyid[g]) for g in arm.data.contact[i].geom} & ids)


def test_gravity_compensation_holds_zero_in_free_space_at_every_orientation():
    arm = SimArm(SCENE)
    arm.reset(TOOL_DOWN_RAD)
    mass, cog, g = arm.tool_gravity_params()
    gravity = kp.GravityCompensator(mass, cog, g)
    q0, f0, t0 = arm.read_wrench()
    assert tool_contacts(arm) == 0
    assert gravity.tareAt([np.concatenate([f0, t0])], [wrap_pi(q) for q in q0]) is not None

    print(f'\nmass {mass:g} kg, CoG {cog} m from ft_site, g {g:g} m/s^2')
    print(f'{"pose":38s} {"tilt":>6s} {"|F| [N]":>10s} {"|tau| [N.m]":>12s} '
          f'{"|F| one-off tare":>17s} {"max qvel":>9s}')
    saw_horizontal = False
    for name, offsets_deg in GRAVITY_POSES:
        q_target = list(TOOL_DOWN_RAD)
        for j, d in offsets_deg.items():
            q_target[j] += math.radians(d)
        arm.seed(q_target)
        arm.settle()
        worst_qvel = 0.0
        for _ in range(STILL_STEPS):
            arm.step_wrench(q_target)
            worst_qvel = max(worst_qvel, arm.qvel_norm())
            assert arm.qvel_norm() < SETTLED_QVEL
        assert tool_contacts(arm) == 0

        q, f, t = arm.read_wrench()
        out = gravity.compensateAt(np.concatenate([f, t]), [wrap_pi(a) for a in q])
        assert out is not None
        f_mag = float(np.linalg.norm(out[:3]))
        tau_mag = float(np.linalg.norm(out[3:]))

        # Orientation for the printout and the horizontal check only; the compensation
        # above used computeFK of q.
        z_tool = tool_rotation(arm)[:, 2]
        tilt_deg = math.degrees(math.acos(-z_tool[2]))
        saw_horizontal = saw_horizontal or abs(z_tool[2]) < HORIZONTAL_MAX_SIN
        print(f'{name:38s} {tilt_deg:6.1f} {f_mag:10.2e} {tau_mag:12.2e} '
              f'{np.linalg.norm(f - f0):17.4f} {worst_qvel:9.1e}')

        assert f_mag < GRAVITY_F_GATE_N, name
        assert tau_mag < GRAVITY_TAU_GATE_NM, name
    assert saw_horizontal


def test_contact_solref_rejects_non_positive_values():
    arm = SimArm(SCENE)
    with pytest.raises(ValueError):
        arm.set_contact_solref(0.0, 1.0)
    with pytest.raises(ValueError):
        arm.set_contact_solref(1.0, -1.0)
