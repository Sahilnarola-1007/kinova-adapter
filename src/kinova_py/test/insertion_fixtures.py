"""Fixed insertion objects for kinova_py's own tests.

kinova_py does not generate plugs and sockets; the task supplies them as an insertion object
(see kinova_py.plug_scene). These are two hand-written objects with exact masses, enough to
exercise the scene assembly and the body. Frames as in plug_scene: plug frame at the plug face,
+z along the prongs; socket frame at the socket face, +z into the socket. Units: metres,
kilograms.
"""

from dataclasses import dataclass

CONTACT_CLASS = {'condim': '3', 'friction': '0.4', 'solref': '0.002 1',
                 'solimp': '0.95 0.99 0.0005'}


@dataclass
class FixtureObject:
    name: str
    plug_geoms_xml: str
    socket_geoms_xml: str
    contact_class: dict
    plug_body_len: float
    seat_depth: float
    lead_depth: float
    socket_half_xy: float
    socket_bottom_z: float
    plug_mass: float        # sum of the plug_* geom masses
    n_prongs: int


def _plate(hole_hx, hole_hy, depth, half=0.035, floor=0.005):
    """Face plate of side 2*half with one centred rectangular hole, and a floor plate."""
    side_hx = (half - hole_hx) / 2
    side_cx = hole_hx + side_hx
    end_hy = (half - hole_hy) / 2
    end_cy = hole_hy + end_hy
    d = depth / 2
    return '\n'.join([
        f'<geom name="sock_left" type="box" size="{side_hx} {half} {d}" pos="{-side_cx} 0 {d}" class="contact"/>',
        f'<geom name="sock_right" type="box" size="{side_hx} {half} {d}" pos="{side_cx} 0 {d}" class="contact"/>',
        f'<geom name="sock_back" type="box" size="{hole_hx} {end_hy} {d}" pos="0 {end_cy} {d}" class="contact"/>',
        f'<geom name="sock_front" type="box" size="{hole_hx} {end_hy} {d}" pos="0 {-end_cy} {d}" class="contact"/>',
        f'<geom name="sock_floor" type="box" size="{half} {half} {floor / 2}" '
        f'pos="0 0 {depth + floor / 2}" class="contact"/>',
    ])


# One box peg 10 x 4 x 12 mm in a hole 1 mm wider on each axis, 3 mm deeper than the peg.
PEG = FixtureObject(
    name='peg',
    plug_geoms_xml='\n'.join([
        '<geom name="plug_body" type="cylinder" size="0.012 0.0125" pos="0 0 -0.0125" '
        'mass="0.027" class="contact"/>',
        '<geom name="plug_peg" type="box" size="0.005 0.002 0.006" pos="0 0 0.006" '
        'mass="0.003" class="contact"/>',
    ]),
    socket_geoms_xml=_plate(0.0055, 0.0025, 0.015),
    contact_class=dict(CONTACT_CLASS),
    plug_body_len=0.025, seat_depth=0.012, lead_depth=0.0,
    socket_half_xy=0.035, socket_bottom_z=0.020,
    plug_mass=0.030, n_prongs=1)

# Two round pins 16 mm long and one flat blade 12 mm long, so the lead depth is 4 mm, on a
# heavier body; one common square hole.
PINS = FixtureObject(
    name='pins',
    plug_geoms_xml='\n'.join([
        '<geom name="plug_body" type="cylinder" size="0.016 0.015" pos="0 0 -0.015" '
        'mass="0.045" class="contact"/>',
        '<geom name="plug_pin_l" type="capsule" size="0.002 0.007" pos="-0.006 0 0.007" '
        'mass="0.002" class="contact"/>',
        '<geom name="plug_pin_r" type="capsule" size="0.002 0.007" pos="0.006 0 0.007" '
        'mass="0.002" class="contact"/>',
        '<geom name="plug_blade" type="box" size="0.003 0.001 0.006" pos="0 0.008 0.006" '
        'mass="0.002" class="contact"/>',
    ]),
    socket_geoms_xml=_plate(0.011, 0.011, 0.019),
    contact_class=dict(CONTACT_CLASS),
    plug_body_len=0.030, seat_depth=0.016, lead_depth=0.004,
    socket_half_xy=0.035, socket_bottom_z=0.024,
    plug_mass=0.051, n_prongs=3)

FIXTURES = (PEG, PINS)
