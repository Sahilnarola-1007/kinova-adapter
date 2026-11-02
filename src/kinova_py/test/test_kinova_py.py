"""Smoke tests for the kinova_py binding: the C++ chain is reachable and behaves through it."""

import math

import kinova_py as kp

# Tool-down hold pose, signed degrees, converted to radians. Every entry is inside
# (-180, 180], so it is already in the wrapped form step() expects.
TOOL_DOWN_DEG = [-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99]
TOOL_DOWN_RAD = [math.radians(d) for d in TOOL_DOWN_DEG]

LAMBDA = 0.05          # DLS damping, the ControlCycle default
TOOL_OFFSET_Z = 0.113  # [m] flange to tip, the ControlCycle default


def make_cycle():
    return kp.ControlCycle(TOOL_DOWN_RAD, kp.SafetyBounds(), LAMBDA, TOOL_OFFSET_Z)


def test_step_with_finite_force_returns_seven_finite_targets():
    cycle = make_cycle()
    result = cycle.step(TOOL_DOWN_RAD, kp.Action(), [0.0, 0.0, 0.0], kp.kDtS)

    assert len(result.q_send) == 7
    assert all(math.isfinite(q) for q in result.q_send)
    assert isinstance(result.ik_ok, bool)


def test_non_finite_force_holds_vz_at_zero():
    cycle = make_cycle()
    nan = float('nan')
    result = cycle.step(TOOL_DOWN_RAD, kp.Action(), [nan, nan, nan], kp.kDtS)

    assert result.vz == 0.0


def test_gate_mutates_the_callers_action():
    # The C++ takes Action& and edits it in place; the edit must land on this
    # object, not on a copy made at the boundary.
    action = kp.Action()
    action.f_des = 5.0
    action.vx = action.vy = 0.1
    action.wx = action.wy = action.wz = 0.2

    kp.gateTangentialChannels(action, False)

    assert action.vx == 0.0
    assert action.vy == 0.0
    assert action.wx == action.wy == action.wz == 0.0
    assert action.f_des == 5.0


def test_sensor_to_tool_follows_rz_minus_90():
    # Sensor +x is tool -y. MuJoCo reports the parent's force on the tool, and the
    # map negates it to the external force, so +x in the site axes is tool +y.
    wrench = kp.sensorToTool([1.0, 0.0, 0.0], [0.0, 0.0, 0.0])

    assert list(wrench.force) == [0.0, 1.0, 0.0]
    assert list(wrench.torque) == [0.0, 0.0, 0.0]
