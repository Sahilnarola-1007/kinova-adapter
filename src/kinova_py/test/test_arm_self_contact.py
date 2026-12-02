"""No contact between bodies of the arm at the settled tool-down pose.

The arm's own links must never touch each other: a self-contact is a constraint force the
real arm does not have, and it loads the joints. Checked in the wipe scene and in a plug
scene, which both build on kinova_sim's gen3.xml.
"""

import math
import os

import mujoco
import pytest

from kinova_py.plug_scene import build_plug_scene
from kinova_py.plug_socket import nominal_plug
from kinova_py.sim_arm import CONTACT_PLUG, CONTACT_WIPE, SimArm

MODELS_DIR = os.environ['KINOVA_SIM_MODELS_DIR']
WIPE_SCENE = os.path.join(MODELS_DIR, 'gen3', 'wipe_scene.xml')

# Tool-down hold pose, signed degrees, converted to radians.
TOOL_DOWN_DEG = [-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99]
TOOL_DOWN_RAD = [math.radians(d) for d in TOOL_DOWN_DEG]

# Socket out of reach, so the plug scene has no workpiece contact either.
FAR_SOCKET_POS = [0.0, -0.6, 0.2]
CLEARANCE_M = 0.001


def _arm_bodies(model):
    """base_link and every body below it: the links, the sensor and the tool load."""
    root = model.body('base_link').id
    out = set()
    for b in range(model.nbody):
        p = b
        while p > root:
            p = int(model.body_parentid[p])
        if p == root:
            out.add(b)
    return out


def _plug_scene(tmp_path):
    path, _ = build_plug_scene(nominal_plug('nema3'), CLEARANCE_M, FAR_SOCKET_POS, [1, 0, 0, 0],
                               str(tmp_path), models_dir=MODELS_DIR)
    return path


@pytest.mark.parametrize('scene', ['wipe', 'plug'])
def test_no_contact_between_arm_bodies_when_settled(scene, tmp_path):
    if scene == 'wipe':
        arm = SimArm(WIPE_SCENE, contact=CONTACT_WIPE)
    else:
        arm = SimArm(_plug_scene(tmp_path), contact=CONTACT_PLUG)
    arm.seed(TOOL_DOWN_RAD)
    arm.settle()

    model, data = arm.model, arm.data
    bodies = _arm_bodies(model)
    self_contacts = []
    for i in range(data.ncon):
        c = data.contact[i]
        b1, b2 = int(model.geom_bodyid[c.geom[0]]), int(model.geom_bodyid[c.geom[1]])
        if b1 in bodies and b2 in bodies:
            self_contacts.append(f'{model.body(b1).name} <-> {model.body(b2).name}, '
                                 f'dist {c.dist * 1e3:.4f} mm')
    print(f'{scene}: {data.ncon} contacts in total, {len(self_contacts)} inside the arm')
    assert not self_contacts, '\n'.join(self_contacts)
