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

# Contact modes: which geoms count as the tool/workpiece contact.
CONTACT_WIPE = 'wipe'    # handle_bar vs block_top, solver parameters on the bar_block pair
CONTACT_PLUG = 'plug'    # any plug_* geom vs any sock_* geom, solver parameters on the geoms
CONTACT_MODES = (CONTACT_WIPE, CONTACT_PLUG)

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

    def __init__(self, scene_path, contact=CONTACT_WIPE):
        """Load the scene. Raises ValueError on a load failure, RuntimeError on a missing element.

        contact selects the tool/workpiece contact: CONTACT_WIPE for the wipe scene's handle bar
        on its block, CONTACT_PLUG for a plug_scene model's plug in its socket.
        """
        if contact not in CONTACT_MODES:
            raise ValueError(f'SimArm: contact must be one of {CONTACT_MODES}, got {contact!r}')
        self.contact_mode = contact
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

        if contact == CONTACT_WIPE:
            # The tool/workpiece contact: the two geoms, and the explicit pair that owns its
            # solver parameters (geom-level solref would be mixed between the two geoms).
            self._bar_geom = _require_id(
                self.model, mujoco.mjtObj.mjOBJ_GEOM, 'handle_bar', 'geom')
            self._block_geom = _require_id(
                self.model, mujoco.mjtObj.mjOBJ_GEOM, 'block_top', 'geom')
            self._bar_block_pair = _require_id(
                self.model, mujoco.mjtObj.mjOBJ_PAIR, 'bar_block', 'contact pair')
            self._tool_geoms = {self._bar_geom}
            self._work_geoms = {self._block_geom}
        else:
            # Contacts are generated dynamically between the geoms, so their solver parameters
            # live on the geoms. Every plug_* and sock_* geom carries the same solref, so the
            # mix of the two sides is that same value.
            names = [self.model.geom(i).name for i in range(self.model.ngeom)]
            self._tool_geoms = {i for i, n in enumerate(names) if n.startswith('plug_')}
            self._work_geoms = {i for i, n in enumerate(names) if n.startswith('sock_')}
            if not self._tool_geoms or not self._work_geoms:
                raise RuntimeError("SimArm: no plug_* or no sock_* geoms in the model")
            self._contact_geoms = np.array(sorted(self._tool_geoms | self._work_geoms))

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
        """(mass [kg], CoG [m], g [m/s^2]) of body `tool` and all its descendants, as a
        GravityCompensator takes them.

        The force sensor reads the weight of everything distal to it, so the load is the
        whole subtree rooted at `tool`. The CoG is measured from ft_site's origin, in body
        `tool`'s axes, which are the computeFK TOOL axes. Raises if a descendant has a joint,
        since its CoG would then move relative to the sensor. g is the magnitude of the
        model's gravity, which must point along world -z.
        """
        tool = self.model.body('tool')
        site = self.model.site('ft_site')
        if int(site.bodyid[0]) != tool.id:
            raise RuntimeError("SimArm: ft_site is not owned by body 'tool'")
        for b in range(tool.id + 1, self.model.nbody):
            p = b
            while p > tool.id:
                p = int(self.model.body_parentid[p])
            if p == tool.id and int(self.model.body_jntnum[b]) > 0:
                raise RuntimeError(f"SimArm: body '{self.model.body(b).name}' below 'tool' has "
                                   'a joint; the tool load is not rigid')
        gx, gy, gz = self.model.opt.gravity
        if gx != 0.0 or gy != 0.0 or not gz < 0.0:
            raise RuntimeError(f'SimArm: gravity {self.model.opt.gravity} is not along world -z')

        # Subtree centre of mass in world, from a scratch MjData so self.data is untouched,
        # then expressed in body `tool`'s frame.
        scratch = mujoco.MjData(self.model)
        scratch.qpos[:] = self.data.qpos
        mujoco.mj_kinematics(self.model, scratch)
        mujoco.mj_comPos(self.model, scratch)
        R_world_tool = scratch.xmat[tool.id].reshape(3, 3)
        com_tool = R_world_tool.T @ (scratch.subtree_com[tool.id] - scratch.xpos[tool.id])
        mass = float(self.model.body_subtreemass[tool.id])
        cog = com_tool - np.array(site.pos)
        return mass, cog, float(-gz)

    def qvel_norm(self):
        """||qvel||_2 over the arm's joints [rad/s]: the quantity the settle gate checks."""
        return float(np.linalg.norm(self.data.qvel[self._dof_adr]))

    def contact_summary(self):
        """Tool <-> workpiece contacts: (count, summed normal force [N], deepest penetration [m]).

        The tool and workpiece are the bar and the block, or the plug and the socket, as
        selected by the contact mode.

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
            if not ((g0 in self._tool_geoms and g1 in self._work_geoms) or
                    (g0 in self._work_geoms and g1 in self._tool_geoms)):
                continue
            mujoco.mj_contactForce(self.model, self.data, i, f)
            normal_sum_n += float(f[0])
            penetration_m = max(penetration_m, -float(c.dist))
            n_contacts += 1
        return n_contacts, normal_sum_n, penetration_m

    def contact_solref(self):
        """(stiffness, damping) of the bar_block pair, both positive, in solref's direct form.

        In plug mode, the solref every plug_* and sock_* geom carries, negated the same way, so
        it is positive once set_contact_solref() has written the direct form and negative while
        the model's (timeconst, dampratio) form is still in place. Raises if the geoms disagree.
        """
        if self.contact_mode == CONTACT_WIPE:
            k, b = self.model.pair_solref[self._bar_block_pair]
            return -float(k), -float(b)
        refs = np.unique(self.model.geom_solref[self._contact_geoms], axis=0)
        if len(refs) != 1:
            raise RuntimeError(f'SimArm: plug and socket geoms carry {len(refs)} different solrefs')
        k, b = refs[0]
        return -float(k), -float(b)

    def set_contact_solref(self, stiffness, damping):
        """Write the bar_block pair's solref as (-stiffness, -damping), MuJoCo's direct form.

        In plug mode, write it on every plug_* and sock_* geom instead; the two sides then
        carry the same value, so the contact uses it unmixed.

        These are the solver's reference-acceleration coefficients, not a spring constant in
        N/m: what a press actually sees also depends on solimp and on the arm's compliance,
        so the realised stiffness has to be measured. Takes effect from the next mj_step.
        """
        if not (stiffness > 0.0 and damping > 0.0):
            raise ValueError(f'SimArm: solref stiffness and damping must be positive, '
                             f'got {stiffness}, {damping}')
        if self.contact_mode == CONTACT_WIPE:
            self.model.pair_solref[self._bar_block_pair] = [-stiffness, -damping]
        else:
            self.model.geom_solref[self._contact_geoms] = [-stiffness, -damping]
