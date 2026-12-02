"""Gymnasium environment for force-conditioned plug insertion on the simulated Gen3.

The env implements the contract; it does not approximate it. Below the contract runs the real
compiled chain: GravityCompensator, then ControlCycle (safety filter, admittance reflex, DLS IK)
and PhaseDetector, once per 1 kHz cycle, with one MuJoCo step per cycle. One policy step holds
one action for kPolicyPeriodCycles cycles.

Two kinds of quantity, kept apart on purpose:

  adapter side   everything the observation is built from: the tared, gravity-compensated wrench
                 in the TOOL frame, and computeFK on the measured joints with the BELIEVED tool
                 offset, expressed in the GIVEN task frame. These are what the arm would have.
  true side      MuJoCo poses and contacts: the TRUE tool_tip in the TRUE socket frame, used only
                 for the reward, the success criterion and the overlap abort. Never observed.

Frames. BASE = MuJoCo world (base_link sits at the world origin, unrotated). TOOL = computeFK's
tool frame. Socket frames have their origin at the centre of the socket face, +z INTO the
socket. TRUE = where the socket is; GIVEN = where the adapter is told it is (TRUE plus a pose
error); the task frame handed to ControlCycle is GIVEN.

Units: metres, radians, newtons, seconds.
"""

import math
import os
import shutil
import tempfile

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from . import _kinova_py as kp
from .plug_scene import build_plug_scene, default_models_dir
from .plug_socket import PLUG_TYPES, sample_clearance, sample_plug
from .sim_arm import CONTACT_PLUG, SimArm

# Settled start: the 19 Oct tool-down pose, tool +z pointing down, joints [deg].
TOOL_DOWN_DEG = (-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99)
TOOL_DOWN_RAD = tuple(math.radians(d) for d in TOOL_DOWN_DEG)

# Where the socket sits while the arm settles, out of the arm's reach from the start pose.
PARKED_SOCKET_POS = (0.0, -0.6, 0.2)   # [m] BASE

# Action map, [-1, 1]^6 -> TASK-frame command.
F_DES_MAX = 14.0        # [N]; below SafetyBounds.f_n_max (15 N), so the filter does not clip it
V_TAN_MAX = 0.03        # [m/s]
OMEGA_MAX = 0.3         # [rad/s]

# Observation scales: each channel divided by its scale, so a typical value is order one.
F_SCALE = 20.0                                       # [N]
TAU_SCALE = 2.0                                      # [N.m]
POS_SCALE = np.array([0.05, 0.05, 0.10])             # [m] GIVEN x, y, z
LIN_SCALE = np.array([0.15, 0.15, 0.02])             # [m/s] GIVEN x, y, z
ANG_SCALE = 0.5                                      # [rad/s]
F_DES_SCALE = 20.0                                   # [N]

N_WRENCH_SAMPLES = 3
OBS_DIM = N_WRENCH_SAMPLES * 6 + 3 + 6 + 6 + kp.kNumPhases + 2

# Episode randomisation.
START_HEIGHT_M = (0.030, 0.040)   # tip above the TRUE socket face, along TRUE -z
START_XY_M = 0.005                # tip offset in TRUE x and y, +-
START_YAW_DEG = 5.0               # tool about TRUE z, +-
START_TILT_DEG = 2.0              # tool about TRUE x and about TRUE y, each +-
TOOL_OFFSET_ERR_M = 0.001         # believed minus true tool offset, +-
REFLEX_KP = (0.0003, 0.001)       # [m/s per N], reflex P gain; ki = 0
EPISODE_S = 30.0

# Success and aborts.
SEAT_TOL_M = 0.001                # TRUE depth >= seat - this ...
SEAT_HOLD_CYCLES = 200            # ... for this many consecutive cycles (0.2 s)
OVERLAP_ABORT_M = 0.0002          # plug-socket penetration that means the solver broke down

# Reward v0, per policy step. GAMMA must equal the learner's discount: potential-based
# shaping only leaves the optimal policy unchanged when the two agree.
GAMMA = 0.99
W_PROGRESS = 5.0
W_FORCE = 1.0
W_PEAK = 2.0
PEAK_FREE_N = 15.0                # |F| above this is penalised
W_JAM_F = 0.5
W_JAM_TAU = 0.5
W_ROUGH = 0.05
W_TIME = 0.01
R_SUCCESS = 100.0
R_ABORT = -50.0
PHI_SCALE = np.array([0.05, 0.05, 0.10])   # [m] x, y, (seat - depth)
REWARD_SCALE_F = 20.0             # [N]
REWARD_SCALE_TAU = 2.0            # [N.m]

TERMINATIONS = ('success', 'overload', 'hold', 'gap', 'nan', 'overlap')


def _wrap_pi(a):
    """Angle [rad] to (-pi, pi], as ControlCycle requires of q_meas."""
    w = math.fmod(a, 2.0 * math.pi)
    if w < 0.0:
        w += 2.0 * math.pi
    return w - 2.0 * math.pi if w > math.pi else w


def _rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == 'x':
        return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    if axis == 'y':
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _mat_to_quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=float).flatten())
    return q


class InsertionEnv(gym.Env):
    """Plug insertion through the locked contract: 6 actions in, OBS_DIM observations out.

    reset() options override one episode's draw (every random number is still drawn, in the
    same order, so a seed means the same episode whatever is overridden):
      plug_type        one of PLUG_TYPES
      nominal_plug     True: mid-range dimensions instead of random ones
      clearance_m      hole minus prong size, per axis [m]
      kp               reflex P gain [m/s per N]
      start_height_m   tip above the TRUE face [m]
      aligned          True: no start x/y offset, yaw or tilt
      frame_error      False: GIVEN = the unshifted socket pose
      tool_offset_error_m  believed minus true tool offset [m]
      true_shift_xy_m  (dx, dy) [m]: the TRUE socket is moved this far in its own x, y after
                       the start is placed, while GIVEN stays on the unshifted pose
    """

    metadata = {'render_modes': []}

    def __init__(self, models_dir=None, work_dir=None, pos_err_m=0.003, yaw_err_deg=3.0,
                 tilt_err_deg=3.0, episode_s=EPISODE_S):
        """pos_err_m, yaw_err_deg, tilt_err_deg: GIVEN-frame error ranges, +-, uniform.

        pos_err_m in GIVEN x and y; yaw_err_deg about z; tilt_err_deg about x and about y,
        each drawn independently. work_dir holds the per-episode scene files; by default a
        temporary directory removed by close().
        """
        super().__init__()
        self.models_dir = default_models_dir() if models_dir is None else models_dir
        self._own_work_dir = work_dir is None
        self.work_dir = tempfile.mkdtemp(prefix='insertion_env_') if work_dir is None else work_dir
        self.pos_err_m = float(pos_err_m)
        self.yaw_err_deg = float(yaw_err_deg)
        self.tilt_err_deg = float(tilt_err_deg)
        self.episode_cycles = int(round(episode_s / kp.kDtS))

        self.action_space = spaces.Box(-1.0, 1.0, shape=(6,), dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(OBS_DIM,), dtype=np.float32)

        self._period = int(kp.kPolicyPeriodCycles)
        self._spacing = int(kp.kWrenchStackSpacingCycles)
        # Cycles (1-based within a policy step) whose wrench enters the observation, oldest
        # first; the newest is the step's last cycle.
        self._sample_cycles = [self._period - self._spacing * i
                               for i in reversed(range(N_WRENCH_SAMPLES))]
        if self._sample_cycles[0] < 1:
            raise RuntimeError('insertion_env: wrench samples do not fit in one policy period')
        self.arm = None

    # ── episode set-up ──────────────────────────────────────────────────────

    def _draw(self, options):
        """Every random number of one episode, in a fixed order, then the overrides."""
        rng = self.np_random
        o = dict(options or {})
        plug_type = PLUG_TYPES[rng.integers(len(PLUG_TYPES))]
        plug_type = o.get('plug_type', plug_type)
        plug = sample_plug(rng, plug_type, nominal=bool(o.get('nominal_plug', False)))
        ep = dict(
            plug=plug,
            clearance_m=sample_clearance(rng),
            kp=float(rng.uniform(*REFLEX_KP)),
            start_height_m=float(rng.uniform(*START_HEIGHT_M)),
            start_xy_m=rng.uniform(-START_XY_M, START_XY_M, 2),
            start_yaw_rad=math.radians(rng.uniform(-START_YAW_DEG, START_YAW_DEG)),
            start_tilt_rad=np.radians(rng.uniform(-START_TILT_DEG, START_TILT_DEG, 2)),
            frame_pos_err_m=rng.uniform(-self.pos_err_m, self.pos_err_m, 2),
            frame_yaw_err_rad=math.radians(rng.uniform(-self.yaw_err_deg, self.yaw_err_deg)),
            frame_tilt_err_rad=np.radians(rng.uniform(-self.tilt_err_deg, self.tilt_err_deg, 2)),
            tool_offset_error_m=float(rng.uniform(-TOOL_OFFSET_ERR_M, TOOL_OFFSET_ERR_M)),
            true_shift_xy_m=np.zeros(2),
        )
        for key in ('clearance_m', 'kp', 'start_height_m', 'tool_offset_error_m'):
            if key in o:
                ep[key] = float(o[key])
        if o.get('aligned', False):
            ep['start_xy_m'] = np.zeros(2)
            ep['start_yaw_rad'] = 0.0
            ep['start_tilt_rad'] = np.zeros(2)
        if o.get('frame_error', True) is False:
            ep['frame_pos_err_m'] = np.zeros(2)
            ep['frame_yaw_err_rad'] = 0.0
            ep['frame_tilt_err_rad'] = np.zeros(2)
        if 'true_shift_xy_m' in o:
            ep['true_shift_xy_m'] = np.asarray(o['true_shift_xy_m'], dtype=float)
        unknown = set(o) - {'plug_type', 'nominal_plug', 'clearance_m', 'kp', 'start_height_m',
                            'aligned', 'frame_error', 'tool_offset_error_m', 'true_shift_xy_m'}
        if unknown:
            raise ValueError(f'insertion_env: unknown reset options {sorted(unknown)}')
        return ep

    def _settled_tip(self, plug, clearance):
        """TRUE tool_tip pose [BASE] at the settled start, with the socket parked out of reach.

        The settled pose depends on the plug's load, so it is found per episode before the
        socket can be placed relative to it.
        """
        path, tool_offset = build_plug_scene(plug, clearance, PARKED_SOCKET_POS, [1, 0, 0, 0],
                                             os.path.join(self.work_dir, 'parked'),
                                             models_dir=self.models_dir)
        arm = SimArm(path, contact=CONTACT_PLUG)
        arm.seed(TOOL_DOWN_RAD)
        arm.settle()
        sid = arm.tool_tip_site_id
        return (arm.data.site_xpos[sid].copy(), arm.data.site_xmat[sid].reshape(3, 3).copy(),
                tool_offset)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        ep = self._draw(options)
        plug = ep['plug']
        p_tip, R_tool, tool_offset_true = self._settled_tip(plug, ep['clearance_m'])

        # Unshifted socket pose S0 from the start draw: the tool, seen from S0, is turned by
        # yaw then tilt and sits at (dx, dy, -h).
        R_s0_tool = (_rot('z', ep['start_yaw_rad']) @ _rot('x', ep['start_tilt_rad'][0])
                     @ _rot('y', ep['start_tilt_rad'][1]))
        R0 = R_tool @ R_s0_tool.T
        dx, dy = ep['start_xy_m']
        o0 = p_tip - R0 @ np.array([dx, dy, -ep['start_height_m']])

        sx, sy = ep['true_shift_xy_m']
        self.R_true = R0
        self.o_true = o0 + R0 @ np.array([sx, sy, 0.0])
        ex, ey = ep['frame_pos_err_m']
        R_err = (_rot('z', ep['frame_yaw_err_rad']) @ _rot('x', ep['frame_tilt_err_rad'][0])
                 @ _rot('y', ep['frame_tilt_err_rad'][1]))
        self.R_given = R0 @ R_err
        self.o_given = o0 + R0 @ np.array([ex, ey, 0.0])

        path, _ = build_plug_scene(plug, ep['clearance_m'], self.o_true, _mat_to_quat(self.R_true),
                                   os.path.join(self.work_dir, 'scene'), models_dir=self.models_dir)
        self.arm = SimArm(path, contact=CONTACT_PLUG)
        self.arm.seed(TOOL_DOWN_RAD)
        self.arm.settle()
        m = self.arm.model
        names = [m.geom(i).name for i in range(m.ngeom)]
        self._plug_geoms = np.array([i for i, n in enumerate(names) if n.startswith('plug_')])
        self._sock_geoms = np.array([i for i, n in enumerate(names) if n.startswith('sock_')])
        if self._overlap_m() > 0.0 or self._plug_socket_contacts() > 0:
            raise RuntimeError('insertion_env: plug touches the socket at the start pose')

        # The adapter below the contract, fresh per episode.
        self.tool_offset_true = tool_offset_true
        self.tool_offset_believed = tool_offset_true + ep['tool_offset_error_m']
        mass, cog, g = self.arm.tool_gravity_params()
        self.gc = kp.GravityCompensator(mass, cog, g)
        q_raw, f_raw, t_raw = self.arm.read_wrench()
        q_meas = [_wrap_pi(q) for q in q_raw]
        if self.gc.tareAt([np.concatenate([f_raw, t_raw])], q_meas) is None:
            raise RuntimeError('insertion_env: gravity tare refused at the start pose')
        self.cycle = kp.ControlCycle(list(TOOL_DOWN_RAD), kp.SafetyBounds(), kp.kDefaultLambda,
                                     self.tool_offset_believed)
        self.cycle.setTaskFrame(self.R_given)
        self.cycle.setReflexGains(ep['kp'], 0.0)
        self.kin = kp.KinovaKinematics(self.tool_offset_believed)
        self.det = kp.PhaseDetector(kp.PhaseParams(plug.lead_depth, plug.seat_depth))

        self.ep = ep
        self.plug = plug
        self.seat = plug.seat_depth
        self.q_send = list(TOOL_DOWN_RAD)
        self.q_prev = q_meas
        self.k = 0
        self.steps = 0
        self.hold_run = 0
        self.seat_run = 0
        self.a_prev = None
        self.f_des = 0.0
        self.f_n = 0.0
        self.phi_prev = self._phi()
        self.sum_f_des = 0.0
        self.peak_f_n = 0.0
        self.peak_F = 0.0
        self.disagree = 0
        self.term_totals = {}

        # Before the first step there is one reading: it fills all wrench slots, and the
        # twist is zero because there is no previous sample to difference against.
        corr = self.gc.compensateAt(np.concatenate([f_raw, t_raw]), q_meas)
        w0 = np.asarray(corr, dtype=float) if corr is not None else np.full(6, np.nan)
        self.wrench_samples = [w0] * N_WRENCH_SAMPLES
        obs = self._observation(q_meas, np.zeros(7))
        return obs, self._step_info(self._true_depth(), self._believed_depth(q_meas), {}, None)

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

    def _true_tip(self):
        """TRUE tool_tip in the TRUE socket frame [m]; z is the TRUE depth."""
        p = self.arm.data.site_xpos[self.arm.tool_tip_site_id]
        return self.R_true.T @ (p - self.o_true)

    def _true_depth(self):
        return float(self._true_tip()[2])

    def _believed_tip(self, q_meas):
        """computeFK tip with the BELIEVED offset, in the GIVEN socket frame [m]."""
        p = self.kin.getPosition(self.kin.computeFK(q_meas))
        return self.R_given.T @ (p - self.o_given)

    def _believed_depth(self, q_meas):
        return float(self._believed_tip(q_meas)[2])

    def _phi(self):
        x, y, depth = self._true_tip()
        return -float(np.linalg.norm([x / PHI_SCALE[0], y / PHI_SCALE[1],
                                      (self.seat - depth) / PHI_SCALE[2]]))

    def _observation(self, q_meas, qdot):
        """The contract observation, adapter side only. Order:

        [0:18]  wrench samples, oldest first; each (Fx, Fy, Fz)/F_SCALE, (tx, ty, tz)/TAU_SCALE,
                TOOL frame, gravity-compensated
        [18:21] tool_tip in the GIVEN socket frame / POS_SCALE
        [21:27] R_given_tool columns 0 and 1
        [27:33] twist J(q) qdot in GIVEN: linear / LIN_SCALE, angular / ANG_SCALE
        [33:33+kNumPhases] phase one-hot
        [-2:]   last f_des / F_DES_SCALE, (f_des - f_n) / F_DES_SCALE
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
            parts += [w[:3] / F_SCALE, w[3:] / TAU_SCALE]
        parts += [pos / POS_SCALE, R_given_tool[:, 0], R_given_tool[:, 1],
                  lin / LIN_SCALE, ang / ANG_SCALE, phase,
                  [self.f_des / F_DES_SCALE, (self.f_des - self.f_n) / F_DES_SCALE]]
        return np.concatenate(parts).astype(np.float32)

    def _step_info(self, true_depth, believed_depth, terms, reason):
        return dict(reward_terms=terms, true_depth_m=true_depth, believed_depth_m=believed_depth,
                    phase=int(self.det.phase()), termination=reason)

    # ── policy step ─────────────────────────────────────────────────────────

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=float).reshape(6), -1.0, 1.0)
        f_des = 0.5 * (a[0] + 1.0) * F_DES_MAX
        cmd = kp.Action()
        cmd.f_des = f_des
        cmd.vx, cmd.vy = a[1] * V_TAN_MAX, a[2] * V_TAN_MAX
        cmd.wx, cmd.wy, cmd.wz = a[3] * OMEGA_MAX, a[4] * OMEGA_MAX, a[5] * OMEGA_MAX
        # Approach law: out of contact the descent speed is the reflex law at f_n = 0, so the
        # policy sets the impact speed through f_des.
        self.cycle.setApproachSpeed(self.ep['kp'] * f_des)
        self.f_des = f_des

        dt = kp.kDtS
        gap_limit = math.radians(kp.kGapAbortDeg)
        reason = None
        n = 0
        force_err_sum = 0.0
        peak_F = 0.0
        jam_f_sum = 0.0
        jam_tau_sum = 0.0
        samples = list(self.wrench_samples)
        q_meas = self.q_prev
        q_last = self.q_prev
        for c in range(1, self._period + 1):
            overlap = self._overlap_m()
            q_raw, f_raw, t_raw = self.arm.step_wrench(self.q_send)
            q_last = q_meas
            q_meas = [_wrap_pi(q) for q in q_raw]
            corr = self.gc.compensateAt(np.concatenate([f_raw, t_raw]), q_meas)
            w = np.asarray(corr, dtype=float) if corr is not None else np.full(6, np.nan)
            r = self.cycle.step(q_meas, cmd, w[:3], dt)
            if not r.ik_ok or math.isnan(r.w):
                self.hold_run += 1           # the previous target is re-sent
            else:
                self.hold_run = 0
                self.q_send = list(r.q_send)
            gap = max(abs(math.remainder(s - m, 2.0 * math.pi))
                      for s, m in zip(self.q_send, q_raw))
            believed_depth = self._believed_depth(q_meas)
            phase = self.det.update(r.in_contact, believed_depth)
            true_depth = self._true_depth()
            self.seat_run = self.seat_run + 1 if true_depth >= self.seat - SEAT_TOL_M else 0
            self.k += 1
            n += 1

            F = float(np.linalg.norm(w[:3]))
            peak_F = max(peak_F, F)
            jam_f_sum += float(np.hypot(w[0], w[1]))
            jam_tau_sum += float(np.hypot(w[3], w[4]))
            if int(phase) >= int(kp.Phase.CONTACT):
                force_err_sum += abs(r.f_n - f_des)
            self.f_n = r.f_n
            self.peak_f_n = max(self.peak_f_n, r.f_n) if math.isfinite(r.f_n) else self.peak_f_n
            if c in self._sample_cycles:
                samples[self._sample_cycles.index(c)] = w

            if not (np.all(np.isfinite(w)) and math.isfinite(r.f_n)
                    and all(math.isfinite(q) for q in q_raw)):
                reason = 'nan'
            elif kp.overloadTripped(r.f_n):
                reason = 'overload'
            elif overlap > OVERLAP_ABORT_M:
                reason = 'overlap'
            elif self.hold_run >= kp.kHoldAbortCycles:
                reason = 'hold'
            elif gap > gap_limit:
                reason = 'gap'
            elif self.seat_run >= SEAT_HOLD_CYCLES:
                reason = 'success'
            if reason is not None:
                break

        # The cycles a termination cut short leave their older samples in place.
        self.wrench_samples = samples
        qdot = np.array([math.remainder(a_ - b_, 2.0 * math.pi)
                         for a_, b_ in zip(q_meas, q_last)]) / dt
        self.q_prev = q_meas
        self.steps += 1
        self.sum_f_des += f_des
        self.peak_F = max(self.peak_F, peak_F)

        terminated = reason is not None
        truncated = (not terminated) and self.k >= self.episode_cycles

        # Reward v0.
        phi_now = 0.0 if terminated else self._phi()
        terms = {
            'progress': W_PROGRESS * (GAMMA * phi_now - self.phi_prev),
            'force': -W_FORCE * (force_err_sum / n) / REWARD_SCALE_F,
            'peak': -W_PEAK * max(0.0, (peak_F - PEAK_FREE_N) / REWARD_SCALE_F) ** 2,
            'jam_force': -W_JAM_F * (jam_f_sum / n) / REWARD_SCALE_F,
            'jam_torque': -W_JAM_TAU * (jam_tau_sum / n) / REWARD_SCALE_TAU,
            'roughness': 0.0 if self.a_prev is None
            else -W_ROUGH * float(np.sum((a - self.a_prev) ** 2)),
            'time': -W_TIME,
            'terminal': (R_SUCCESS if reason == 'success'
                         else R_ABORT if terminated else 0.0),
        }
        for key, v in terms.items():
            if not math.isfinite(v):
                terms[key] = 0.0         # a NaN step is scored by its terminal alone
        reward = float(sum(terms.values()))
        for key, v in terms.items():
            self.term_totals[key] = self.term_totals.get(key, 0.0) + v
        self.phi_prev = phi_now
        self.a_prev = a

        believed_seated = int(self.det.phase()) == int(kp.Phase.SEATED)
        true_seated = self.seat_run >= SEAT_HOLD_CYCLES
        if believed_seated != true_seated:
            self.disagree += 1

        obs = self._observation(q_meas, qdot)
        if not np.all(np.isfinite(obs)):
            obs = np.nan_to_num(obs, nan=0.0, posinf=0.0, neginf=0.0)
            if not terminated:
                reason, terminated, truncated = 'nan', True, False
        info = self._step_info(true_depth, believed_depth, terms, reason)
        if terminated or truncated:
            info['episode_summary'] = self._episode_summary(
                reason if terminated else 'time_limit', true_depth, believed_depth)
        return obs, reward, terminated, truncated, info

    def _episode_summary(self, reason, true_depth, believed_depth):
        iv = self.cycle.interventions()
        return dict(
            plug_type=self.plug.plug_type, clearance_m=self.ep['clearance_m'], kp=self.ep['kp'],
            tool_offset_true_m=self.tool_offset_true,
            tool_offset_believed_m=self.tool_offset_believed,
            termination=reason, true_depth_m=true_depth, believed_depth_m=believed_depth,
            seat_m=self.seat, mean_f_des_N=self.sum_f_des / self.steps,
            peak_f_n_N=self.peak_f_n, peak_F_N=self.peak_F, length_steps=self.steps,
            length_s=self.k * kp.kDtS, seated_disagree_steps=self.disagree,
            reward_totals=dict(self.term_totals),
            interventions=dict(force_scaled=iv.force_scaled, v_tan_scaled=iv.v_tan_scaled,
                               omega_scaled=iv.omega_scaled,
                               workspace_refused=iv.workspace_refused,
                               joint_vel_scaled=iv.joint_vel_scaled,
                               joint_pos_refused=iv.joint_pos_refused,
                               non_finite_rejected=iv.non_finite_rejected))

    def close(self):
        if self._own_work_dir and os.path.isdir(self.work_dir):
            shutil.rmtree(self.work_dir, ignore_errors=True)
        super().close()
