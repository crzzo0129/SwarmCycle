"""Mechanical fit of MAD / MKS Mini to the ring15 chassis, lengths in mm.

Use existing M2A windows and the tested M2B cage as the two axial stops.
M2D is a new machined plate option, not a request to drill the purchased PCB.
Modelled screw diameters represent envelopes, not tap drill diameters.
"""
from archive.hardware.r1b_fit import core as c
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain

b = c.b
# View from -X, drawing coordinates U=-Y, V=Z-200. See M2A_MKS_俯视尺寸/04.
BOARD_HOLES = [(y, z) for y in (-28.3, 28.3) for z in (174.25, 201.75, 225.75)]


def _round(x0, x1, y, z, diameter):
    return c.cyl((x0, y, z), b.X, diameter/2, x1-x0)


def _pcd(d):
    r = d / 2
    return [(-r, 200), (0, 200-r), (r, 200), (0, 200+r)]


def _key(side):
    """One integral anti-rotation ear in the existing Z192..208 opening."""
    def block(x0, x1, y0, y1):
        return c.box(x0, y0 if side > 0 else -y1, 192.2, x1-x0, y1-y0, 15.6)

    # The 37.3 mm relief leaves the Ø72 motor unobstructed.
    return c.fuse(block(-95, -92.05, 31.5, 42), block(-92.05, -86.5, 37.3, 42))


def _adapter(blank):
    # Same 63 x 58 rear plate datum, stepped side ears, integral stand-offs.
    # The boss at -92 bridges the nominal 0.05 mm rear gap at the stationary face.
    plate = c.fuse(blank, _key(-1), _key(1), _round(-92.10, -92, 0, 200, 33),
                   *[_round(-96.45, -93.45, y, z, 5.6) for y, z in BOARD_HOLES])
    plate = c.cut(plate, _round(-94, -91, 0, 200, 8),
                  *[_round(-94, -91, y, z, 3.4) for y, z in _pcd(25)],
                  *[_round(-97, -91, y, z, 3) for y, z in BOARD_HOLES])
    refiner = ShapeUpgrade_UnifySameDomain(plate, True, True, True)
    refiner.Build()
    return refiner.Shape()


def _headers():
    # The previous single rectangular box 66.1 covered both top mounting points.
    # These bodies use the 2P, 3P and AUX reference dimensions, clipped at the PCB.
    # The community 2P housing recedes to Y=-24.4068 at the top (Z>=228.5).
    # This stepped bound avoids a fictitious corner clash with the M2B cage.
    power = c.box(-118.65, -24.977, 216.502, 20.4, 19.61, 12.52)
    return {
        'Drive MKS power 2P reference': c.cut(power, c.box(-119,-26,228.5,22,1.59,2)),
        'Drive MKS phase 3P reference': c.box(-118.65,-5.031,216.486,20.4,29.13,12.52),
        'Drive MKS AUX reference': c.box(-106.95,24.275,215.257,8.7,6.8,7.5),
    }


def _aux_relief():
    # Open to the cage face so the AUX shoulder clears throughout assembly.
    # R1 at each corner avoids a square inside notch in the cage.
    return c.fuse(c.box(-108,26,214.25,14,4.9,9.5),
                  c.box(-108,30,215.25,14,1.9,7.5),
                  *[_round(-108,-94,30.9,z,2) for z in (215.25,222.75)])


def design(items):
    """Return additional bodies and cut tools in the original vehicle frame."""
    out = _headers()
    out['Drive M2D keyed adapter'] = _adapter(items['M2D'])
    cuts = {'M2B': [_aux_relief()], 'M2D': None, 'M2E:66.1': None,
            'M2E:66.0': [_round(-99, -96, y, z, 3.3) for y, z in BOARD_HOLES]}
    for i, (y, z) in enumerate(BOARD_HOLES, 1):
        # Nominal M3x5, 2.90 mm inside the custom tapped post, no rear protrusion.
        out[f'Drive PCB {i} back insulator'] = b.ring((-96.65,y,z), b.X,2.8,1.65,.2)
        out[f'Drive PCB {i} face insulator'] = b.ring((-98.55,y,z), b.X,2.75,1.65,.3)
        out[f'Drive PCB {i} M3x5 envelope'] = c.fuse(
            _round(-101.55,-98.55,y,z,5.5), _round(-98.55,-93.55,y,z,3))

    # PCD25 rear and PCD22 output holes in the supplied model are 3 mm deep.
    # Use smooth gauges only. Confirm thread, thread depth and head style on the
    # real motor. No threads or bores are added to the supplied motor geometry.
    for i, (y, z) in enumerate(_pcd(25), 1):
        out[f'Drive MAD rear {i} gauge'] = c.fuse(
            _round(-95.55,-93.55,y,z,5.5), _round(-93.55,-89.55,y,z,3))
    # The rotating 0.05 mm gap is taken up by one face shim, not four loose rings.
    out['Drive MF034 face shim'] = c.cut(
        b.ring((-56.65,0,200),b.X,15,5,.05),
        *[_round(-57,-56,y,z,3.4) for y,z in _pcd(22)])
    for i,(y,z) in enumerate(_pcd(22), 1):
        out[f'Drive MAD output {i} gauge'] = c.fuse(
            _round(-59,-52,y,z,2.5), _round(-52,-49.5,y,z,4.5))
    return out, cuts