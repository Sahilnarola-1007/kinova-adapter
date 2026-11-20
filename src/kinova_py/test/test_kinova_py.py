"""Smoke tests for the kinova_py binding: the C++ chain is reachable and behaves through it."""

import gc
import math

import kinova_py as kp

# Tool-down hold pose, signed degrees, converted to radians. Every entry is inside
# (-180, 180], so it is already in the wrapped form step() expects.
TOOL_DOWN_DEG = [-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99]
TOOL_DOWN_RAD = [math.radians(d) for d in TOOL_DOWN_DEG]

def make_cycle():
    return kp.ControlCycle(TOOL_DOWN_RAD, kp.SafetyBounds(),
                           kp.kDefaultLambda, kp.kDefaultToolOffsetZ)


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


def action_channels(a):
    return [a.f_des, a.vx, a.vy, a.wx, a.wy, a.wz]


def test_surface_source_before_contact_asks_for_force_only():
    src = kp.SurfaceTaskSource(kp.SurfaceTaskProfile(), True)

    assert action_channels(src.at(10.0)) == [src.profile().f_des_n, 0.0, 0.0, 0.0, 0.0, 0.0]
    assert math.isnan(src.wipeStart())
    assert math.isnan(src.wipeEnd())
    assert math.isnan(src.unloadStart())


def test_surface_source_wipes_and_unloads_after_first_contact():
    src = kp.SurfaceTaskSource(kp.SurfaceTaskProfile(), True)
    p = src.profile()
    src.onContact(1.0)
    src.onContact(2.0)   # only the first call counts

    assert src.wipeStart() == 1.0 + p.settle_s
    # A quarter period into the wipe the sine peaks at A = pi * stroke / T.
    peak = src.at(src.wipeStart() + p.wipe_period_s / 4.0)
    assert math.isclose(peak.vx, math.pi * p.stroke_m / p.wipe_period_s, rel_tol=1e-12)
    assert peak.f_des == p.f_des_n
    assert src.at(src.unloadStart()).f_des == 0.0


def test_gravity_compensator_refusals_cross_as_none_and_value_error():
    gc = kp.GravityCompensator(0.1, [0.0, 0.0, 0.0445], 9.81)
    assert (gc.mass(), gc.g(), gc.tared()) == (0.1, 9.81, False)

    raw = [0.0, 0.0, 0.981, 0.0, 0.0, 0.0]
    assert gc.compensateAt(raw, TOOL_DOWN_RAD) is None      # before any tare
    assert gc.tare([], [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]) is None
    assert gc.tareAt([[float('nan')] * 6], TOOL_DOWN_RAD) is None
    assert not gc.tared()

    bias = gc.tareAt([raw], TOOL_DOWN_RAD)
    assert bias.shape == (6,)
    out = gc.compensateAt(raw, TOOL_DOWN_RAD)
    assert out.shape == (6,)
    assert max(abs(v) for v in out) < 1e-12

    for bad in [(-0.1, [0.0, 0.0, 0.0], 9.81), (0.1, [0.0, 0.0, 0.0], 0.0)]:
        try:
            kp.GravityCompensator(*bad)
        except ValueError:
            continue
        raise AssertionError(f'GravityCompensator{bad} did not raise ValueError')


def make_holder(period_cycles):
    # The source is local, so only the holder's keep_alive can keep it alive.
    src = kp.SurfaceTaskSource(kp.SurfaceTaskProfile(), True)
    src.onContact(0.0)
    return kp.ActionHolder(src, period_cycles, kp.kDtS)


def test_holder_repeats_one_action_per_period_and_outlives_its_source():
    period = 5   # owned by this test, not the placeholder policy period
    holder = make_holder(period)
    gc.collect()

    # A period boundary one period into the wipe window (contact at 0 s, settle
    # 3 s), where vx is non-zero and changes from one period to the next.
    first = int(round(kp.SurfaceTaskProfile().settle_s / kp.kDtS)) + period
    actions = [action_channels(holder.value(c)) for c in range(first, first + period + 1)]

    assert all(a == actions[0] for a in actions[:period])
    assert actions[0][1] != 0.0
    assert actions[period][1] != actions[0][1]
