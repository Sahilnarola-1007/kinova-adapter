"""plug_scene against the wipe scene it is assembled from.

The plug scene must reuse the arm and the MAE sensor unchanged and put the plug where the
returned tool offset says. Each check fails on a specific assembly mistake: a dropped or
duplicated sensor element, a plug load outside body `tool`, a wrong offset, gravity
parameters that miss part of the load, or a contact stiffness that is not applied.
"""

import math
import os
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from kinova_py.plug_scene import HOLDER_MASS, build_plug_scene
from kinova_py.plug_socket import PLUG_TYPES, nominal_plug, sample_plug
from kinova_py.sim_arm import CONTACT_PLUG, SETTLED_QVEL, SimArm

MODELS_DIR = os.environ['KINOVA_SIM_MODELS_DIR']
WIPE_SCENE = os.path.join(MODELS_DIR, 'gen3', 'wipe_scene.xml')

# Tool-down hold pose, signed degrees, converted to radians.
TOOL_DOWN_DEG = [-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99]
TOOL_DOWN_RAD = [math.radians(d) for d in TOOL_DOWN_DEG]

# Further poses for the sensor-frame comparison, signed degrees.
OTHER_POSES_DEG = [[0, 0, 0, 0, 0, 0, 0],
                   [30, -20, 45, -60, 10, 40, -90]]

CLEARANCE_M = 0.001
START_HEIGHT_M = 0.035      # longest prong tip above the socket face along tool +z
FAR_SOCKET_POS = [0.0, -0.6, 0.2]   # out of reach, for the first build that finds the tip

# One nominal plug per type (every nominal plug weighs 0.04 kg) and one random plug per
# type from a fixed seed, so the plug mass, and with it the load, varies between cases.
RANDOM_PLUG_SEED = 20261124
_rng = np.random.default_rng(RANDOM_PLUG_SEED)
PLUG_CASES = ([(f'{t}-nominal', nominal_plug(t)) for t in PLUG_TYPES] +
              [(f'{t}-random', sample_plug(_rng, t)) for t in PLUG_TYPES])

OFFSET_GATE_M = 1e-9
FRAME_GATE = 1e-12
WEIGHT_REL_GATE = 0.01
MASS_GATE_KG = 1e-9
COG_GATE_M = 1e-9
# The geom masses are written to the XML with 6 significant digits, so the model's load
# differs from 0.080 + plug.mass by up to ~5e-8 kg for a random plug; this bound records that.
SPEC_MASS_GATE_KG = 1e-7
G = 9.81

# Press: the socket face sits this far before the commanded plug face, along tool +z.
PRESS_OVERLAP_M = 0.001
# A press needs ~5000 steps to settle (the wipe scene's press budget); 2000 is not enough.
PRESS_STEPS = 5000
# Two solrefs in MuJoCo's direct form (stiffness, damping). The soft one is the wipe
# scene's calibrated bar/block value (about 7 N/mm); the stiff one is 4x the stiffness with
# the damping scaled by sqrt(4), so the damping ratio is the same.
SOFT_SOLREF = (11.5, 20.0)
STIFF_SOLREF = (46.0, 40.0)


def _site_pose(model, data, name):
    i = model.site(name).id
    return data.site_xpos[i].copy(), data.site_xmat[i].reshape(3, 3).copy()


def _kinematics(model, q_rad):
    data = mujoco.MjData(model)
    arm_qpos = [model.joint(f'joint_{j + 1}').qposadr[0] for j in range(7)]
    data.qpos[arm_qpos] = q_rad
    mujoco.mj_kinematics(model, data)
    return data


def _tip_at_tool_down(plug, out_dir):
    """tool_tip position [m, world] and rotation (columns = tool axes in world) at the
    commanded tool-down pose, from a build with the socket out of reach."""
    path, _ = build_plug_scene(plug, CLEARANCE_M, FAR_SOCKET_POS, [1, 0, 0, 0], out_dir,
                               models_dir=MODELS_DIR)
    model = mujoco.MjModel.from_xml_path(path)
    return _site_pose(model, _kinematics(model, TOOL_DOWN_RAD), 'tool_tip')


def _build_with_socket_at(plug, out_dir, depth_along_z):
    """Build with the socket face depth_along_z [m] along tool +z from the commanded tip,
    aligned with the tool axes."""
    tip, R = _tip_at_tool_down(plug, out_dir)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, R.flatten())
    return build_plug_scene(plug, CLEARANCE_M, tip + depth_along_z * R[:, 2], quat, out_dir,
                            models_dir=MODELS_DIR)


@pytest.fixture(scope='module', params=PLUG_CASES, ids=[c[0] for c in PLUG_CASES])
def scene(request, tmp_path_factory):
    name, plug = request.param
    path, tool_offset_z = _build_with_socket_at(plug, tmp_path_factory.mktemp(name),
                                                START_HEIGHT_M)
    return plug, path, tool_offset_z


def test_builds_with_one_sensor_site_and_tip(scene):
    _, path, _ = scene
    model = mujoco.MjModel.from_xml_path(path)
    site_names = [model.site(i).name for i in range(model.nsite)]
    assert site_names.count('ft_site') == 1
    assert site_names.count('tool_tip') == 1
    forces = [i for i in range(model.nsensor)
              if model.sensor_type[i] == mujoco.mjtSensor.mjSENS_FORCE]
    assert len(forces) == 1
    assert model.sensor(forces[0]).name == 'ft_force'
    assert model.sensor_objid[forces[0]] == model.site('ft_site').id


def test_tool_offset_matches_measured_tip(scene):
    _, path, tool_offset_z = scene
    model = mujoco.MjModel.from_xml_path(path)
    data = _kinematics(model, TOOL_DOWN_RAD)
    pinch, _ = _site_pose(model, data, 'pinch_site')
    tip, _ = _site_pose(model, data, 'tool_tip')
    distance = float(np.linalg.norm(tip - pinch))
    print(f'pinch_site -> tool_tip {distance:.12f} m, tool_offset_z {tool_offset_z:.12f} m')
    assert abs(distance - tool_offset_z) <= OFFSET_GATE_M


def test_free_space_reading_is_holder_and_plug_weight(scene):
    plug, path, _ = scene
    arm = SimArm(path, contact=CONTACT_PLUG)
    arm.seed(TOOL_DOWN_RAD)
    arm.settle()
    n_contacts, _, _ = arm.contact_summary()
    _, f_tool = arm.read()
    expected = (HOLDER_MASS + plug.mass) * G
    print(f'plug mass {plug.mass:.6f} kg: |F| = {np.linalg.norm(f_tool):.6f} N, '
          f'expected {expected:.6f} N, plug-socket contacts {n_contacts}')
    assert n_contacts == 0
    assert abs(np.linalg.norm(f_tool) - expected) <= WEIGHT_REL_GATE * expected


def test_ft_site_frame_equals_wipe_scene(scene):
    _, path, _ = scene
    plug_model = mujoco.MjModel.from_xml_path(path)
    wipe_model = mujoco.MjModel.from_xml_path(WIPE_SCENE)
    for q_deg in [TOOL_DOWN_DEG] + OTHER_POSES_DEG:
        q = [math.radians(d) for d in q_deg]
        p_plug, R_plug = _site_pose(plug_model, _kinematics(plug_model, q), 'ft_site')
        p_wipe, R_wipe = _site_pose(wipe_model, _kinematics(wipe_model, q), 'ft_site')
        assert np.max(np.abs(p_plug - p_wipe)) <= FRAME_GATE
        assert np.max(np.abs(R_plug - R_wipe)) <= FRAME_GATE


def test_gravity_params_are_holder_plus_plug(scene):
    plug, path, _ = scene
    arm = SimArm(path, contact=CONTACT_PLUG)
    arm.seed(TOOL_DOWN_RAD)
    mass, cog, g = arm.tool_gravity_params()

    # Explicit sum over the holder and plug geoms: masses as written in the scene XML,
    # centres from the model at the seeded pose, expressed in TOOL axes from ft_site.
    xml_mass = {e.get('name'): float(e.get('mass'))
                for e in ET.parse(path).iter('geom')
                if e.get('name') == 'holder' or (e.get('name') or '').startswith('plug_')}
    assert 'holder' in xml_mass and len(xml_mass) == 1 + 1 + len(plug.prongs)
    model, data = arm.model, arm.data
    total = sum(xml_mass.values())
    com_world = sum(m * data.geom_xpos[model.geom(n).id] for n, m in xml_mass.items()) / total
    tool = model.body('tool').id
    R_world_tool = data.xmat[tool].reshape(3, 3)
    site_world = data.site_xpos[model.site('ft_site').id]
    cog_expected = R_world_tool.T @ (com_world - site_world)

    print(f'plug mass {plug.mass:.9f} kg: mass {mass:.12f} kg (geoms {total:.12f}), '
          f'CoG {cog} m (geoms {cog_expected}), g {g}')
    assert abs(mass - total) <= MASS_GATE_KG
    assert abs(mass - (HOLDER_MASS + plug.mass)) <= SPEC_MASS_GATE_KG
    assert np.max(np.abs(cog - cog_expected)) <= COG_GATE_M


def _press_penetration(path, solref):
    """Write solref in plug mode, check it landed on every plug_*/sock_* geom, hold the
    tool-down pose for PRESS_STEPS, and return the deepest plug-socket penetration [m]."""
    arm = SimArm(path, contact=CONTACT_PLUG)
    arm.set_contact_solref(*solref)
    model = arm.model
    contact_geoms = [i for i in range(model.ngeom)
                     if model.geom(i).name.startswith(('plug_', 'sock_'))]
    assert contact_geoms
    for i in contact_geoms:
        assert list(model.geom_solref[i]) == [-solref[0], -solref[1]], model.geom(i).name
    assert arm.contact_solref() == solref

    arm.seed(TOOL_DOWN_RAD)
    for _ in range(PRESS_STEPS):
        arm.step(TOOL_DOWN_RAD)
    n_contacts, normal_n, penetration_m = arm.contact_summary()
    print(f'solref {solref}: ||qvel|| {arm.qvel_norm():.3e} rad/s, contacts {n_contacts}, '
          f'normal {normal_n:.4f} N, penetration {penetration_m * 1e3:.6f} mm')
    assert arm.qvel_norm() < SETTLED_QVEL, 'press never settled'
    assert n_contacts > 0, 'no plug-socket contact: the press never happened'
    return penetration_m


def test_plug_mode_solref_is_applied_and_changes_the_press(tmp_path):
    # The commanded plug face is PRESS_OVERLAP_M past the socket face: socket face at
    # tip - (seat_depth + overlap) along tool +z, prongs centred in their holes.
    plug = nominal_plug('nema3')
    path, _ = _build_with_socket_at(plug, tmp_path, -(plug.seat_depth + PRESS_OVERLAP_M))
    soft = _press_penetration(path, SOFT_SOLREF)
    stiff = _press_penetration(path, STIFF_SOLREF)
    assert stiff < soft
