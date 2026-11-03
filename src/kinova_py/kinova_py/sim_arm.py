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

    def qvel_norm(self):
        """||qvel||_2 over the arm's joints [rad/s]: the quantity the settle gate checks."""
        return float(np.linalg.norm(self.data.qvel[self._dof_adr]))
