"""KinovaGen3Body on a fixed insertion object: reset, one step, early stop, an abort.

See test_body.md for what each test proves and what it does not. The contract-level checks
(layout, units, frames) live with the contract, as the body conformance test.
"""

import os

import numpy as np
import pytest
from insertion_fixtures import PEG

import kinova_py as kp
from kinova_py.body import ABORTS, OBS_DIM, KinovaGen3Body

MODELS_DIR = os.environ['KINOVA_SIM_MODELS_DIR']
START_HEIGHT_M = 0.035
OVERLAP_ABORT_M = 0.0002
F_DES_N = 2.0
STOP_AT_CYCLE = 5


@pytest.fixture(scope='module')
def body():
    b = KinovaGen3Body(models_dir=MODELS_DIR)
    yield b
    b.close()


def _reset(body, overlap_abort_m=OVERLAP_ABORT_M):
    p_tip, R_tool = body.settled_tip(PEG)
    o = p_tip + R_tool @ np.array([0.0, 0.0, START_HEIGHT_M])
    return body.reset(PEG, (o, R_tool), (o, R_tool), 0.0, overlap_abort_m,
                      np.random.default_rng(0))


def test_reset_and_one_step(body):
    res = _reset(body)
    assert res.obs.shape == (OBS_DIM,) and np.all(np.isfinite(res.obs))
    assert len(res.cycles) == 1 and res.abort is None
    res = body.step(np.array([F_DES_N, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert len(res.cycles) == kp.kPolicyPeriodCycles
    assert res.abort is None and not res.stopped
    assert np.all(np.isfinite(res.obs))
    # The newest wrench slot is the last cycle's wrench.
    assert np.array_equal(res.obs[12:18], res.cycles[-1].wrench_tool)
    assert res.obs[-2] == F_DES_N and res.obs[-1] == F_DES_N - res.cycles[-1].f_n


def test_stop_callback_ends_the_step(body):
    _reset(body)
    seen = []

    def stop(rec):
        seen.append(rec)
        return len(seen) == STOP_AT_CYCLE

    res = body.step(np.zeros(6), stop=stop)
    assert res.stopped and res.abort is None and len(res.cycles) == STOP_AT_CYCLE


def test_overlap_threshold_is_the_one_passed_in(body):
    # A negative threshold is exceeded by zero overlap, so the first cycle aborts, and the
    # abort wins over a stop requested on the same cycle.
    _reset(body, overlap_abort_m=-1.0)
    res = body.step(np.zeros(6), stop=lambda rec: True)
    assert res.abort == 'overlap' and res.abort in ABORTS
    assert not res.stopped and len(res.cycles) == 1
