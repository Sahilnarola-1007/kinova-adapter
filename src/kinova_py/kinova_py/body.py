"""The simulated Kinova Gen3 as a body backend for a contract task (body "kinova_gen3_7dof").

Everything below the contract runs here: the compiled chain (GravityCompensator, then
ControlCycle with its safety filter, admittance reflex and DLS IK, and PhaseDetector) once
per 1 kHz cycle, with one MuJoCo step per cycle. One step() holds one command for
kPolicyPeriodCycles cycles. The body also builds the observation, in PHYSICAL units, in the
contract layout; the task applies the contract's fixed scales.

Two kinds of quantity, kept apart on purpose:

  adapter side   what the observation is built from: the tared, gravity-compensated wrench in
                 the TOOL frame, and computeFK on the measured joints with the BELIEVED tool
                 offset, expressed in the GIVEN task frame. These are what the arm would have.
  privileged     MuJoCo state handed back per cycle for the task's reward and success check:
                 the TRUE tool_tip pose in BASE and the plug-socket overlap. Never observed.

The task supplies the plug and socket as an insertion object (see plug_scene) and the TRUE
and GIVEN socket poses. This module does not know the reward or the success criterion; the
task ends a step early through step()'s stop callback.

Frames. BASE = MuJoCo world (base_link sits at the world origin, unrotated). TOOL = computeFK's
tool frame. Socket frames have their origin at the centre of the socket face, +z INTO the
socket. GIVEN = where the adapter is told the socket is; it is the task frame handed to
ControlCycle. Units: metres, radians, newtons, seconds.
"""

import math
import os
import shutil
import tempfile
from dataclasses import dataclass

import mujoco
import numpy as np

from . import _kinova_py as kp
from .plug_scene import build_plug_scene, default_models_dir
from .sim_arm import CONTACT_PLUG, SimArm

BODY_NAME = 'kinova_gen3_7dof'

# Settled start: the tool-down pose, tool +z pointing down, joints [deg].
TOOL_DOWN_DEG = (-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99)
TOOL_DOWN_RAD = tuple(math.radians(d) for d in TOOL_DOWN_DEG)

# Where the socket sits while the arm settles, out of the arm's reach from the start pose.
PARKED_SOCKET_POS = (0.0, -0.6, 0.2)   # [m] BASE

# Reflex P gain range drawn per episode [m/s per N]; ki = 0. Below the contract, so it may be
# re-tuned per robot.
REFLEX_KP = (0.0003, 0.001)

# Observation layout this body builds: 3 wrench samples, position, two rotation columns,
# linear and angular velocity, phase one-hot, last f_des and f_des - f_n.
N_WRENCH_SAMPLES = 3
OBS_DIM = N_WRENCH_SAMPLES * 6 + 3 + 6 + 6 + kp.kNumPhases + 2

# Aborts, in the order they are checked within a cycle.
ABORTS = ('nan', 'overload', 'overlap', 'hold', 'gap')


def _wrap_pi(a):
    """Angle [rad] to (-pi, pi], as ControlCycle requires of q_meas."""
    w = math.fmod(a, 2.0 * math.pi)
    if w < 0.0:
        w += 2.0 * math.pi
    return w - 2.0 * math.pi if w > math.pi else w


def _mat_to_quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=float).flatten())
    return q


@dataclass
class CycleRecord:
    """One control cycle, after its physics step.

    wrench_tool      (6,) gravity-compensated Fx Fy Fz [N], tx ty tz [N.m], TOOL frame; NaN
                     if compensation failed
    f_n              [N] ControlCycle's measured normal force, positive = pressing
    in_contact       ControlCycle's contact switch
    phase            PhaseDetector phase index after this cycle
    tip_base         (3,) TRUE tool_tip position [m] BASE (privileged)
    believed_depth_m computeFK tip, BELIEVED offset, along GIVEN +z from the GIVEN face [m]
    """
    wrench_tool: np.ndarray
    f_n: float
    in_contact: bool
    phase: int
    tip_base: np.ndarray
    believed_depth_m: float


@dataclass
class StepResult:
    """obs: (OBS_DIM,) physical units. cycles: one CycleRecord per cycle run. abort: one of
    ABORTS or None. stopped: True when the stop callback ended the step."""
    obs: np.ndarray
    cycles: list
    abort: str
    stopped: bool


class KinovaGen3Body:
    """The simulated Gen3 with its MAE sensor and a plug holder, driven through the contract."""

    name = BODY_NAME

    def __init__(self, models_dir=None, work_dir=None):
        """work_dir holds the per-episode scene files; by default a temporary directory removed
        by close()."""
        self.models_dir = default_models_dir() if models_dir is None else models_dir
        self._own_work_dir = work_dir is None
        self.work_dir = tempfile.mkdtemp(prefix='kinova_body_') if work_dir is None else work_dir
        self._period = int(kp.kPolicyPeriodCycles)
        self._spacing = int(kp.kWrenchStackSpacingCycles)
        # Cycles (1-based within a policy step) whose wrench enters the observation, oldest
        # first; the newest is the step's last cycle.
        self._sample_cycles = [self._period - self._spacing * i
                               for i in reversed(range(N_WRENCH_SAMPLES))]
        if self._sample_cycles[0] < 1:
            raise RuntimeError('kinova body: wrench samples do not fit in one policy period')
        self.arm = None

    # ── properties the contract checks ──────────────────────────────────────

    @property
    def dt_s(self):
        return float(kp.kDtS)

    @property
    def policy_period_s(self):
        return self._period * kp.kDtS

    @property
    def wrench_spacing_s(self):
        return self._spacing * kp.kDtS

    @property
    def phase_names(self):
        return tuple(kp.Phase(i).name for i in range(kp.kNumPhases))

    @property
    def f_n_max_N(self):
        return float(kp.SafetyBounds().f_n_max)

    # ── episode set-up ──────────────────────────────────────────────────────

    def settled_tip(self, obj):
        """TRUE tool_tip (p [m] BASE, R_base_tool) at the settled start, socket parked.

        The settled pose depends on the plug's load, so it is found per episode before the
        task can place the socket relative to it.
        """
        path, _ = build_plug_scene(obj, PARKED_SOCKET_POS, [1, 0, 0, 0],
                                   os.path.join(self.work_dir, 'parked'),
                                   models_dir=self.models_dir)
        arm = SimArm(path, contact=CONTACT_PLUG)
        arm.seed(TOOL_DOWN_RAD)
        arm.settle()
        sid = arm.tool_tip_site_id
        return arm.data.site_xpos[sid].copy(), arm.data.site_xmat[sid].reshape(3, 3).copy()

    def reset(self, obj, socket_true, task_given, tool_offset_error_m, overlap_abort_m, rng,
              kp_gain=None):
        """Start an episode; return the first StepResult (no cycles run).

        obj: insertion object. socket_true, task_given: (origin [m] BASE, R_base_socket) of
        the TRUE socket and of the GIVEN task frame. tool_offset_error_m: believed minus true
        tool offset [m]. overlap_abort_m: plug-socket penetration that aborts [m]. rng: numpy
        Generator for the body's own draws (the reflex kp); kp_gain overrides that draw.
        Raises if the plug touches the socket or the gravity tare is refused at the start.
        """
        kp_draw = float(rng.uniform(*REFLEX_KP))
        self.kp = kp_draw if kp_gain is None else float(kp_gain)
        o_true, R_true = socket_true
        self.o_given, self.R_given = np.asarray(task_given[0]), np.asarray(task_given[1])
        self.overlap_abort_m = float(overlap_abort_m)

        path, tool_offset_true = build_plug_scene(obj, o_true, _mat_to_quat(R_true),
                                                  os.path.join(self.work_dir, 'scene'),
                                                  models_dir=self.models_dir)
        self.arm = SimArm(path, contact=CONTACT_PLUG)
        self.arm.seed(TOOL_DOWN_RAD)
        self.arm.settle()
        m = self.arm.model
        names = [m.geom(i).name for i in range(m.ngeom)]
        self._plug_geoms = np.array([i for i, n in enumerate(names) if n.startswith('plug_')])
        self._sock_geoms = np.array([i for i, n in enumerate(names) if n.startswith('sock_')])
        if self._overlap_m() > 0.0 or self._plug_socket_contacts() > 0:
            raise RuntimeError('kinova body: plug touches the socket at the start pose')

        self.tool_offset_true = tool_offset_true
        self.tool_offset_believed = tool_offset_true + tool_offset_error_m
        mass, cog, g = self.arm.tool_gravity_params()
        self.gc = kp.GravityCompensator(mass, cog, g)
        q_raw, f_raw, t_raw = self.arm.read_wrench()
        q_meas = [_wrap_pi(q) for q in q_raw]
        if self.gc.tareAt([np.concatenate([f_raw, t_raw])], q_meas) is None:
            raise RuntimeError('kinova body: gravity tare refused at the start pose')
        self.cycle = kp.ControlCycle(list(TOOL_DOWN_RAD), kp.SafetyBounds(), kp.kDefaultLambda,
                                     self.tool_offset_believed)
        self.cycle.setTaskFrame(self.R_given)
        self.cycle.setReflexGains(self.kp, 0.0)
        self.kin = kp.KinovaKinematics(self.tool_offset_believed)
        self.det = kp.PhaseDetector(kp.PhaseParams(obj.lead_depth, obj.seat_depth))

        self.q_send = list(TOOL_DOWN_RAD)
        self.q_prev = q_meas
        self.hold_run = 0
        self.f_des = 0.0
        self.f_n = 0.0

        # Before the first step there is one reading: it fills all wrench slots, and the
        # twist is zero because there is no previous sample to difference against.
        corr = self.gc.compensateAt(np.concatenate([f_raw, t_raw]), q_meas)
        w0 = np.asarray(corr, dtype=float) if corr is not None else np.full(6, np.nan)
        self.wrench_samples = [w0] * N_WRENCH_SAMPLES
        rec = CycleRecord(wrench_tool=w0, f_n=self.f_n, in_contact=False,
                          phase=int(self.det.phase()),
                          tip_base=self.arm.data.site_xpos[self.arm.tool_tip_site_id].copy(),
                          believed_depth_m=self._believed_depth(q_meas))
        return StepResult(obs=self._observation(q_meas, np.zeros(7)), cycles=[rec], abort=None,
                          stopped=False)

    # ── per-cycle helpers ───────────────────────────────────────────────────

    def _overlap_m(self):
        """Deepest plug-socket penetration [m], positive = overlap, from the last mj_step."""
        d = self.arm.data
        n = d.ncon
        if n == 0:
            return 0.0
        g = d.contact.geom[:n]
        a, b = g[:, 0], g[:, 1]
        pair = ((np.isin(a, self._plug_geoms) & np.isin(b, self._sock_geoms)) |
                (np.isin(a, self._sock_geoms) & np.isin(b, self._plug_geoms)))
        if not pair.any():
            return 0.0
        return max(0.0, float(np.max(-d.contact.dist[:n][pair])))

    def _plug_socket_contacts(self):
        d = self.arm.data
        n = d.ncon
        if n == 0:
            return 0
        g = d.contact.geom[:n]
        return int(np.sum(np.isin(g[:, 0], self._plug_geoms) & np.isin(g[:, 1], self._sock_geoms)
                          | np.isin(g[:, 0], self._sock_geoms) & np.isin(g[:, 1], self._plug_geoms)))

    def _believed_depth(self, q_meas):
        """computeFK tip with the BELIEVED offset, along GIVEN +z from the GIVEN face [m]."""
        p = self.kin.getPosition(self.kin.computeFK(q_meas))
        return float((self.R_given.T @ (p - self.o_given))[2])

    def _observation(self, q_meas, qdot):
        """The contract observation in physical units, adapter side only. Order:

        [0:18]  wrench samples, oldest first; each Fx, Fy, Fz [N], tx, ty, tz [N.m], TOOL
                frame, gravity-compensated
        [18:21] tool_tip in the GIVEN socket frame [m]
        [21:27] R_given_tool columns 0 and 1
        [27:33] twist J(q) qdot in GIVEN: linear [m/s], angular [rad/s]
        [33:33+kNumPhases] phase one-hot
        [-2:]   last f_des [N], f_des - f_n [N]
        """
        T = self.kin.computeFK(q_meas)
        R_given_tool = self.R_given.T @ self.kin.getRotation(T)
        pos = self.R_given.T @ (self.kin.getPosition(T) - self.o_given)
        tw = self.kin.computeJacobian(q_meas) @ qdot
        lin = self.R_given.T @ tw[:3]
        ang = self.R_given.T @ tw[3:]
        phase = np.zeros(kp.kNumPhases)
        phase[int(self.det.phase())] = 1.0
        parts = []
        for w in self.wrench_samples:
            parts += [w[:3], w[3:]]
        parts += [pos, R_given_tool[:, 0], R_given_tool[:, 1], lin, ang, phase,
                  [self.f_des, self.f_des - self.f_n]]
        return np.concatenate(parts)

    # ── policy step ─────────────────────────────────────────────────────────

    def step(self, cmd, stop=None):
        """Hold cmd = [f_des N, vx, vy m/s, wx, wy, wz rad/s] (GIVEN task frame) for one policy
        period; return a StepResult.

        stop(record) is called on every cycle; when it returns True and no abort tripped on
        that cycle, the step ends after it. An abort ends the step with that reason, checked
        in ABORTS order.
        """
        f_des = cmd[0]
        action = kp.Action()
        action.f_des = f_des
        action.vx, action.vy = cmd[1], cmd[2]
        action.wx, action.wy, action.wz = cmd[3], cmd[4], cmd[5]
        # Approach law: out of contact the descent speed is the reflex law at f_n = 0, so the
        # policy sets the impact speed through f_des.
        self.cycle.setApproachSpeed(self.kp * f_des)
        self.f_des = f_des

        dt = kp.kDtS
        gap_limit = math.radians(kp.kGapAbortDeg)
        abort = None
        stopped = False
        records = []
        samples = list(self.wrench_samples)
        q_meas = self.q_prev
        q_last = self.q_prev
        sid = self.arm.tool_tip_site_id
        for c in range(1, self._period + 1):
            overlap = self._overlap_m()
            q_raw, f_raw, t_raw = self.arm.step_wrench(self.q_send)
            q_last = q_meas
            q_meas = [_wrap_pi(q) for q in q_raw]
            corr = self.gc.compensateAt(np.concatenate([f_raw, t_raw]), q_meas)
            w = np.asarray(corr, dtype=float) if corr is not None else np.full(6, np.nan)
            r = self.cycle.step(q_meas, action, w[:3], dt)
            if not r.ik_ok or math.isnan(r.w):
                self.hold_run += 1           # the previous target is re-sent
            else:
                self.hold_run = 0
                self.q_send = list(r.q_send)
            gap = max(abs(math.remainder(s - m, 2.0 * math.pi))
                      for s, m in zip(self.q_send, q_raw))
            believed_depth = self._believed_depth(q_meas)
            phase = self.det.update(r.in_contact, believed_depth)
            self.f_n = r.f_n
            if c in self._sample_cycles:
                samples[self._sample_cycles.index(c)] = w
            rec = CycleRecord(wrench_tool=w, f_n=r.f_n, in_contact=bool(r.in_contact),
                              phase=int(phase), tip_base=self.arm.data.site_xpos[sid].copy(),
                              believed_depth_m=believed_depth)
            records.append(rec)
            stop_now = bool(stop(rec)) if stop is not None else False

            if not (np.all(np.isfinite(w)) and math.isfinite(r.f_n)
                    and all(math.isfinite(q) for q in q_raw)):
                abort = 'nan'
            elif kp.overloadTripped(r.f_n):
                abort = 'overload'
            elif overlap > self.overlap_abort_m:
                abort = 'overlap'
            elif self.hold_run >= kp.kHoldAbortCycles:
                abort = 'hold'
            elif gap > gap_limit:
                abort = 'gap'
            elif stop_now:
                stopped = True
            if abort is not None or stopped:
                break

        # The cycles an early end cut short leave their older samples in place.
        self.wrench_samples = samples
        qdot = np.array([math.remainder(a_ - b_, 2.0 * math.pi)
                         for a_, b_ in zip(q_meas, q_last)]) / dt
        self.q_prev = q_meas
        return StepResult(obs=self._observation(q_meas, qdot), cycles=records, abort=abort,
                          stopped=stopped)

    def interventions(self):
        """Cumulative safety-filter interventions this episode, by bound."""
        iv = self.cycle.interventions()
        return dict(force_scaled=iv.force_scaled, v_tan_scaled=iv.v_tan_scaled,
                    omega_scaled=iv.omega_scaled, workspace_refused=iv.workspace_refused,
                    joint_vel_scaled=iv.joint_vel_scaled, joint_pos_refused=iv.joint_pos_refused,
                    non_finite_rejected=iv.non_finite_rejected)

    def close(self):
        if self._own_work_dir and os.path.isdir(self.work_dir):
            shutil.rmtree(self.work_dir, ignore_errors=True)
