"""Per-episode insertion scene: the Gen3 and its MAE sensor carrying a procedural plug, and a socket.

The scene is assembled from kinova_sim's installed model files, never retyped from them:

  gen3.xml            the arm, inlined, with an absolute meshdir
  tool_mae_handle.xml its SENSOR elements only (ft_sensor, ft_housing, tool, ft_site), kept
                      exactly as written there; the handle geoms and the handle's tool_tip
                      are dropped
  wipe_scene.xml      every scene-level element (timestep, visual, floor, light, the ft_force /
                      ft_torque sensors) except the block and its bar_block contact pair

In place of the handle, inside body `tool` and in TOOL axes (ft_site keeps its own quat):
a holder cylinder from z = 0 to HOLDER_LEN, then body `plug` whose frame is the plug face, then
site `tool_tip` at the longest prong tip. Body `tool` owns ft_site, so the F/T sensor reads the
holder and the plug, and nothing proximal to the measuring plane.

One flattened file is written per call. An included file would not do: MuJoCo resolves an
included file's mesh paths against that file's directory and ignores its meshdir, and the
tool include inside gen3.xml has to be replaced, which an include cannot express.

The plug and socket come from the task as an insertion object, which this module reads by
attribute and never imports:

  plug_geoms_xml   geoms named plug_*, in the plug frame (origin at the plug face, +z along
                   the prongs)
  socket_geoms_xml geoms named sock_*, in the socket frame
  contact_class    geom attributes of default class "contact", used by every geom above
  plug_body_len    plug frame origin to the back of the plug body [m]
  seat_depth       plug face to the longest prong tip [m]
  socket_half_xy   half side of the socket's footprint in socket x and y [m]
  socket_bottom_z  socket face to the socket's lowest point, along socket +z [m]

Frames: socket_pos [m] and socket_quat (w, x, y, z) place the socket frame in the world;
socket +z points INTO the socket, the insertion direction. Units: metres, kilograms.
"""

import copy
import os
import xml.etree.ElementTree as ET

import numpy as np

SCENE_FILE = 'plug_scene.xml'

# Generic holder between the sensor's tool-side face and the plug, not the lab fixture.
HOLDER_R = 0.015         # [m]
HOLDER_LEN = 0.060       # [m], along tool +z from ft_site
HOLDER_MASS = 0.080      # [kg]

# tool_mae_handle.xml, split by name. Anything in that file outside these two sets is an
# error: a new element has to be classified before it can be carried over or dropped.
SENSOR_ELEMENTS = {'ft_sensor', 'ft_housing', 'tool', 'ft_site'}
HANDLE_ELEMENTS = {'handle_base', 'handle_bar', 'handle_leg_px', 'handle_leg_nx', 'tool_tip'}

# wipe_scene.xml elements that belong to the wipe task and are not carried over.
WIPE_ONLY_BODIES = {'block'}
WIPE_ONLY_PAIRS = {'bar_block'}

PEDESTAL_HALF = 0.05     # [m], half side of the pedestal footprint
PEDESTAL_GAP = 0.002     # [m] between the pedestal top and the socket's lowest point


def default_models_dir():
    """kinova_sim's installed models/ directory."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('kinova_sim'), 'models')


def _fmt(*v):
    return ' '.join(f'{x:.9g}' for x in v)


def _fragment(xml):
    """Elements of an XML fragment with several top-level elements."""
    return list(ET.fromstring(f'<root>{xml}</root>'))


def _sensor_body(tool_xml_path):
    """ft_sensor from tool_mae_handle.xml with the HANDLE elements removed, otherwise unchanged."""
    root = ET.parse(tool_xml_path).getroot()
    named = {e.get('name') for e in root.iter() if e.get('name') is not None}
    unknown = named - SENSOR_ELEMENTS - HANDLE_ELEMENTS
    missing = SENSOR_ELEMENTS - named
    if unknown or missing:
        raise RuntimeError(f'plug_scene: {tool_xml_path} does not match the sensor/handle split '
                           f'(unclassified {sorted(unknown)}, missing {sorted(missing)})')
    sensor = copy.deepcopy(root.find('body'))
    for parent in sensor.iter():
        for child in list(parent):
            if child.get('name') in HANDLE_ELEMENTS:
                parent.remove(child)
    return sensor


def _tool_load(obj):
    """Holder, plug body and tool_tip, to go inside body `tool` in TOOL axes."""
    holder = ET.Element('geom', {
        'name': 'holder', 'type': 'cylinder', 'fromto': _fmt(0, 0, 0, 0, 0, HOLDER_LEN),
        'size': _fmt(HOLDER_R), 'mass': _fmt(HOLDER_MASS),
        'contype': '0', 'conaffinity': '0', 'rgba': '0.85 0.45 0.3 1'})
    plug_body = ET.Element('body', {'name': 'plug', 'pos': _fmt(0, 0, HOLDER_LEN + obj.plug_body_len)})
    plug_body.extend(_fragment(obj.plug_geoms_xml))
    tip = ET.Element('site', {
        'name': 'tool_tip', 'pos': _fmt(0, 0, HOLDER_LEN + obj.plug_body_len + obj.seat_depth)})
    return [holder, plug_body, tip]


def _quat_to_mat(q):
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _socket_elements(obj, socket_pos, socket_quat):
    """Socket body at socket_pos/socket_quat, and a pedestal from the floor up to below it."""
    pos = np.asarray(socket_pos, dtype=float)
    body = ET.Element('body', {'name': 'socket', 'pos': _fmt(*pos), 'quat': _fmt(*socket_quat)})
    body.extend(_fragment(obj.socket_geoms_xml))

    # Lowest world point of the socket's bounding box, face plate to floor plate.
    R = _quat_to_mat(socket_quat)
    bottom = obj.socket_bottom_z
    half = obj.socket_half_xy
    corners = np.array([[sx * half, sy * half, sz]
                        for sx in (-1, 1) for sy in (-1, 1) for sz in (0.0, bottom)])
    lowest = float(np.min(pos[2] + corners @ R[2]))
    top = lowest - PEDESTAL_GAP
    if not top > 0.0:
        raise ValueError(f'plug_scene: socket reaches z = {lowest:.4f} m, no room for a pedestal')
    pedestal = ET.Element('geom', {
        'name': 'pedestal', 'type': 'box', 'size': _fmt(PEDESTAL_HALF, PEDESTAL_HALF, top / 2),
        'pos': _fmt(pos[0], pos[1], top / 2), 'rgba': '0.45 0.47 0.5 1'})
    return [body, pedestal]


def build_plug_scene(obj, socket_pos, socket_quat, out_dir, models_dir=None):
    """Write the scene for one episode; return (model_path, tool_offset_z).

    obj: the insertion object (see the module docstring).
    tool_offset_z [m] is the pinch_site -> tool_tip distance along the tool axis, the value
    computeFK's tool offset takes for this plug.
    """
    models_dir = default_models_dir() if models_dir is None else models_dir
    gen3_dir = os.path.join(models_dir, 'gen3')

    root = ET.parse(os.path.join(gen3_dir, 'gen3.xml')).getroot()
    root.set('model', 'gen3 plug scene')
    root.find('compiler').set('meshdir', os.path.abspath(os.path.join(gen3_dir, 'assets')))

    # The tool include inside bracelet_link becomes the sensor with the plug load.
    sensor = _sensor_body(os.path.join(gen3_dir, 'tool_mae_handle.xml'))
    tool = next(b for b in sensor.iter('body') if b.get('name') == 'tool')
    tool.extend(_tool_load(obj))
    parent = next(p for p in root.iter() if p.find('include') is not None)
    include = parent.find('include')
    parent.insert(list(parent).index(include), sensor)
    parent.remove(include)

    contact_class = ET.Element('default', {'class': 'contact'})
    ET.SubElement(contact_class, 'geom', dict(obj.contact_class))
    root.find('default').append(contact_class)

    # Scene-level content of wipe_scene.xml, in its order, after the arm: what its
    # <include file="gen3.xml"/> does, minus the wipe workpiece.
    for el in ET.parse(os.path.join(gen3_dir, 'wipe_scene.xml')).getroot():
        if el.tag == 'include':
            continue
        el = copy.deepcopy(el)
        if el.tag == 'worldbody':
            for b in [b for b in el if b.tag == 'body' and b.get('name') in WIPE_ONLY_BODIES]:
                el.remove(b)
            el.extend(_socket_elements(obj, socket_pos, socket_quat))
        elif el.tag == 'contact':
            for p in [p for p in el if p.get('name') in WIPE_ONLY_PAIRS]:
                el.remove(p)
            if len(el) == 0:
                continue
        root.append(el)

    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, SCENE_FILE)
    ET.ElementTree(root).write(path, encoding='unicode')

    ft_site_z = float(tool.get('pos').split()[2])
    tool_offset_z = ft_site_z + HOLDER_LEN + obj.plug_body_len + obj.seat_depth
    return path, tool_offset_z
