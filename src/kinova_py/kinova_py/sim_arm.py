"""The simulated Gen3 as a runner sees it: radians in, radians and newtons out.

Not a Kortex look-alike: no degrees, no angle wrapping, no frame or command ids,
no session, no sleeping and no clock. The runner owns time and calls step() once
per control cycle; each call advances the physics by exactly one mj_step.

Feedback is taken BEFORE the step, so the reading a cycle acts on is one cycle
stale, the pessimistic ordering the hardware loop is tested against. As in any
MuJoCo state after mj_step, sensordata (and site_xpos) were computed at the
start of the last step, one step behind qpos.

No tare: step() and read() return the tool-frame force with no offset removed.
The caller tares, exactly as on hardware; read() gives it a free-space reading.

Units: radians, newtons, seconds.
"""

import mujoco
import numpy as np

from . import sensorToTool

# A contract constant, not a model property: ControlCycle takes std::array<double, 7>.
NUM_JOINTS = 7

# Settling at the hold pose: a fixed budget of 1 ms steps, then a check that the arm
# is actually still. Free space converges in about 1000 steps (||qvel|| ~1e-9), so
# 2000 is a 2x budget. The gate sits far above the ~1e-9 settled value and far below
# the ~2e-2 seen early in a transient, so it separates settled from still-moving
# without being brittle.
SETTLE_STEPS = 2000
SETTLED_QVEL = 1e-3  # [rad/s], ||qvel||_2 over the arm's joints


def _require_id(model, obj_type, name, kind):
    i = mujoco.mj_name2id(model, obj_type, name)
    if i < 0:
        raise RuntimeError(f"SimArm: {kind} '{name}' not found in the model")
    return i


class SimArm:
    """One simulated Gen3 loaded from a scene file; every name resolved once."""

    def __init__(self, scene_path):
        """Load the scene. Raises ValueError on a load failure, RuntimeError on a missing element."""
        self.model = mujoco.MjModel.from_xml_path(scene_path)
        self.data = mujoco.MjData(self.model)

        # By name, never by position: qpos index j is not assumed to be joint j.
        names = [f'joint_{j + 1}' for j in range(NUM_JOINTS)]
        joint_ids = [_require_id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n, 'joint')
                     for n in names]
        self._qpos_adr = np.array([self.model.jnt_qposadr[i] for i in joint_ids])
        self._dof_adr = np.array([self.model.jnt_dofadr[i] for i in joint_ids])
        self._actuator_id = np.array(
            [_require_id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n, 'actuator')
             for n in names])

        self.tool_tip_site_id = _require_id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, 'tool_tip', 'site')
        ft_force_id = _require_id(
            self.model, mujoco.mjtObj.mjOBJ_SENSOR, 'ft_force', 'sensor')
        self._ft_force_adr = int(self.model.sensor_adr[ft_force_id])
        ft_torque_id = _require_id(
            self.model, mujoco.mjtObj.mjOBJ_SENSOR, 'ft_torque', 'sensor')
        self._ft_torque_adr = int(self.model.sensor_adr[ft_torque_id])

        # The tool/workpiece contact: the two geoms, and the explicit pair that owns its
        # solver parameters (geom-level solref would be mixed between the two geoms).
        self._bar_geom = _require_id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, 'handle_bar', 'geom')
        self._block_geom = _require_id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, 'block_top', 'geom')
        self._bar_block_pair = _require_id(
            self.model, mujoco.mjtObj.mjOBJ_PAIR, 'bar_block', 'contact pair')

    def seed(self, q_rad):
        """Place the arm at q_rad [rad] at rest, with the servo targets on the same pose."""
        q = np.asarray(q_rad, dtype=float)
        self.data.qpos[self._qpos_adr] = q
        self.data.ctrl[self._actuator_id] = q
        self.data.qvel[self._dof_adr] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def settle(self):
        """Hold the current targets for SETTLE_STEPS steps; raise if the arm is still moving."""
        for _ in range(SETTLE_STEPS):
            mujoco.mj_step(self.model, self.data)
        speed = self.qvel_norm()
        if not speed < SETTLED_QVEL:
            raise RuntimeError(
                f'SimArm: not settled after {SETTLE_STEPS} steps: '
                f'||qvel|| = {speed:.3e} rad/s (gate {SETTLED_QVEL:.0e})')

    def reset(self, q_start_rad):
        """Start a new episode at q_start_rad [rad]: clear all of data, then seed() and settle().

        mj_resetData returns data to its defaults: time 0, qpos to the model's qpos0, qvel,
        ctrl, applied forces and the solver's warm-start acceleration zeroed, contacts and
        constraint rows dropped, sensordata cleared. Raises like settle() if the arm is still
        moving afterwards.

        The model is not touched: a solref written with set_contact_solref() persists across
        reset(), so the caller re-applies whatever an episode needs.
        """
        mujoco.mj_resetData(self.model, self.data)
        self.seed(q_start_rad)
        self.settle()

    def step(self, q_send_rad):
        """Command q_send_rad [rad], advance one mj_step, return the pre-step (q_rad, f_tool)."""
        self.data.ctrl[self._actuator_id] = np.asarray(q_send_rad, dtype=float)
        feedback = self.read()
        mujoco.mj_step(self.model, self.data)
        return feedback

    def read(self):
        """Return (q_rad [rad], f_tool [N, computeFK TOOL frame, ON the tool, untared]) without stepping."""
        q_rad = self.data.qpos[self._qpos_adr].copy()
        f_raw = self.data.sensordata[self._ft_force_adr:self._ft_force_adr + 3].copy()
        f_tool = np.array(sensorToTool(f_raw, np.zeros(3)).force)
        return q_rad, f_tool

    def step_wrench(self, q_send_rad):
        """step() with the torque: command, advance one mj_step, return the pre-step
        (q_rad, f_tool, t_tool) as read_wrench() gives it."""
        self.data.ctrl[self._actuator_id] = np.asarray(q_send_rad, dtype=float)
        feedback = self.read_wrench()
        mujoco.mj_step(self.model, self.data)
        return feedback

    def read_wrench(self):
        """Return (q_rad [rad], f_tool [N], t_tool [N.m]) without stepping.

        Both are ON the tool, computeFK TOOL frame, untared, from one sensorToTool() call.
        t_tool is taken about ft_site's origin, the tool-side face of the sensor housing:
        MuJoCo reports a torque sensor about its site's origin.
        [SPEC — MAE support] torque is reported about the sensor's tool-side
        face, which is ft_site.
        """
        q_rad = self.data.qpos[self._qpos_adr].copy()
        f_raw = self.data.sensordata[self._ft_force_adr:self._ft_force_adr + 3].copy()
        t_raw = self.data.sensordata[self._ft_torque_adr:self._ft_torque_adr + 3].copy()
        w = sensorToTool(f_raw, t_raw)
        return q_rad, np.array(w.force), np.array(w.torque)

    def tool_gravity_params(self):
        """(mass [kg], CoG [m], g [m/s^2]) of body `tool`, as a GravityCompensator takes them.

        The CoG is measured from ft_site's origin, in body `tool`'s axes, which are the
        computeFK TOOL axes. The mass is the body's own; raises if `tool` carries child bodies,
        since the sensor would then also read their weight. g is the magnitude of the model's
        gravity, which must point along world -z.
        """
        tool = self.model.body('tool')
        site = self.model.site('ft_site')
        if int(site.bodyid[0]) != tool.id:
            raise RuntimeError("SimArm: ft_site is not owned by body 'tool'")
        mass = float(tool.mass[0])
        if float(self.model.body_subtreemass[tool.id]) != mass:
            raise RuntimeError("SimArm: body 'tool' has child bodies; their weight is not modelled")
        gx, gy, gz = self.model.opt.gravity
        if gx != 0.0 or gy != 0.0 or not gz < 0.0:
            raise RuntimeError(f'SimArm: gravity {self.model.opt.gravity} is not along world -z')
        cog = np.array(tool.ipos) - np.array(site.pos)
        return mass, cog, float(-gz)

    def qvel_norm(self):
        """||qvel||_2 over the arm's joints [rad/s]: the quantity the settle gate checks."""
        return float(np.linalg.norm(self.data.qvel[self._dof_adr]))

    def contact_summary(self):
        """Tool bar <-> block contacts: (count, summed normal force [N], deepest penetration [m]).

        Penetration is positive when the geoms overlap. The contacts and their forces are
        from the last mj_step's collision and solve, the same instant as the sensordata the
        next step()/read() returns, so call this BEFORE step() to pair it with that reading.
        """
        n_contacts = 0
        normal_sum_n = 0.0
        penetration_m = 0.0
        f = np.zeros(6)
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            g0, g1 = int(c.geom[0]), int(c.geom[1])
            if not ((g0 == self._bar_geom and g1 == self._block_geom) or
                    (g0 == self._block_geom and g1 == self._bar_geom)):
                continue
            mujoco.mj_contactForce(self.model, self.data, i, f)
            normal_sum_n += float(f[0])
            penetration_m = max(penetration_m, -float(c.dist))
            n_contacts += 1
        return n_contacts, normal_sum_n, penetration_m

    def contact_solref(self):
        """(stiffness, damping) of the bar_block pair, both positive, in solref's direct form."""
        k, b = self.model.pair_solref[self._bar_block_pair]
        return -float(k), -float(b)

    def set_contact_solref(self, stiffness, damping):
        """Write the bar_block pair's solref as (-stiffness, -damping), MuJoCo's direct form.

        These are the solver's reference-acceleration coefficients, not a spring constant in
        N/m: what a press actually sees also depends on solimp and on the arm's compliance,
        so the realised stiffness has to be measured. Takes effect from the next mj_step.
        """
        if not (stiffness > 0.0 and damping > 0.0):
            raise ValueError(f'SimArm: solref stiffness and damping must be positive, '
                             f'got {stiffness}, {damping}')
        self.model.pair_solref[self._bar_block_pair] = [-stiffness, -damping]
