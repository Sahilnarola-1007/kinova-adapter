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


def test_contact_solref_rejects_non_positive_values():
    arm = SimArm(SCENE)
    with pytest.raises(ValueError):
        arm.set_contact_solref(0.0, 1.0)
    with pytest.raises(ValueError):
        arm.set_contact_solref(1.0, -1.0)
