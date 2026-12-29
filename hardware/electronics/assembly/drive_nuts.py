"""MKS Mini on its aluminium M2D adapter. Vehicle coordinates, millimetres.

Load the six square nuts from +X before marrying M2D to the motor. Fit the
MKS PCB from -X before closing the M2B cage. Model threads at nominal OD.
"""
import json
from pathlib import Path

from .reference import c, layout, clean, valid, BOARD_HOLES, _key, REF
from .fittings import cap

HOST = 'Drive M2D keyed adapter'
X = c.b.X
FRONT, SEAT, REAR = -96.45, -94.95, -92.05
UNDER_HEAD, LENGTH = -98.55, 6
# DIN 562 M3 per https://www.westfieldfasteners.co.uk/Datasheets/Nut_SqThin_M.pdf
AF, HEIGHT = 5.5, 1.8
POCKET, R = 5.65, .2


def _boss(y, z):
    """Keep the plate perimeter at |Y|=31.5, Z=171..229 and grow inboard."""
    y0, y1 = max(y-4.5, -31.5), min(y+4.5, 31.5)
    z0, z1 = max(z-4.5, 171), min(z+4.5, 229)
    return c.box(FRONT, y0, z0, -93.4-FRONT, y1-y0, z1-z0)


def _pocket(y, z):
    # Blind corner radius for a shaped EDM electrode. Square nut corners are
    # left sharp in the gauge so fit does not rely on a supplier's chamfer.
    half = POCKET/2
    inner = half-R
    depth = -91.9-SEAT
    return clean(c.fuse(
        c.box(SEAT, y-half, z-inner, depth, POCKET, 2*inner),
        c.box(SEAT, y-inner, z-half, depth, 2*inner, POCKET),
        *(c.cyl((SEAT, y+u, z+v), X, R, depth)
          for u in (-inner, inner) for v in (-inner, inner))))


def build(items):
    remove = {HOST} | {f'Drive PCB {i} M3x5 envelope' for i in range(1, 7)}
    assert remove <= items.keys(), remove - items.keys()
    kept = {k: g for k, g in items.items() if k not in remove}
    add, seats, sweeps, drivers = {}, [], {}, {}
    rear_stops = []
    pockets = [_pocket(y, z) for y, z in BOARD_HOLES]
    bosses = [_boss(y, z) for y, z in BOARD_HOLES]
    bores = [c.cyl((FRONT-.1, y, z), X, 1.65, 5) for y, z in BOARD_HOLES]
    body = clean(c.cut(c.fuse(items[HOST], *bosses), *bores, *pockets))
    add[HOST] = body
    for i, (y, z) in enumerate(BOARD_HOLES, 1):
        prefix = f'Drive PCB {i} '
        nut = c.cut(c.box(SEAT, y-AF/2, z-AF/2, HEIGHT, AF, AF),
                    c.cyl((SEAT-.1, y, z), X, 1.5, HEIGHT+.2))
        bolt = cap((UNDER_HEAD, y, z), X, 3, LENGTH)
        add[prefix+'M3 square nut'] = nut
        add[prefix+f'M3x{LENGTH}'] = bolt
        sweeps[prefix+'nut loading'] = c.box(SEAT, y-AF/2, z-AF/2, 12, AF, AF)
        drivers[prefix+'cap loading'] = c.cyl((-150, y, z), X, 2.75, 48.45)
        chain = [bolt, kept[prefix+'face insulator'], kept['M2E:66.0'],
                 kept[prefix+'back insulator'], body, nut, bolt]
        assert all(c.distance(a, g) < layout.EPS for a, g in zip(chain, chain[1:])), i
        seats.append((bolt, nut))
        # At the four outside holes only the inboard corner is backed by the
        # motor. Test even the nut position furthest from the centreline.
        play = (POCKET-AF)/2
        yy = y+play if y > 0 else y-play
        zz = z+play if z > 200 else z-play
        probe = c.cut(c.box(-92, yy-AF/2, zz-AF/2, .01, AF, AF),
                      c.cyl((-92.1, yy, zz), X, 1.5, .2))
        rear_stops.append(round(c.common(probe, kept['M2C'])/.01, 4))

    assert all(valid(g) for g in add.values()) and not add.keys() & kept.keys()
    ears = [_key(side) for side in (-1, 1)]
    assert all(abs(c.vol(e)-c.common(e, body)) < layout.EPS for e in ears)
    # M2B is installed last. Test the full head diameter for front access.
    before_cage = {k: g for k, g in kept.items() if k != 'M2B'}
    checks = {
        'clashes_mm3': layout.clashes(add) + layout.clashes(add, kept),
        'rear_nut_loading_mm3': layout.clashes(sweeps, {HOST: body}),
        'front_access_before_M2B_mm3': layout.clashes(drivers, before_cage),
        'seats': len(seats),
        'DIN562_M3_AF_height_mm': [AF, HEIGHT],
        'pocket_AF_R_depth_mm': [POCKET, R, round(REAR-SEAT, 3)],
        'web_mm': round(SEAT-FRONT, 3),
        'min_outer_wall_mm': round(31.5-28.3-POCKET/2, 4),
        'pocket_to_integral_ear_mm': min(c.distance(p, e) for p in pockets for e in ears),
        'ear_to_motor_mm': min(c.distance(e, kept['M2C']) for e in ears),
        'tip_beyond_nut_mm': round(UNDER_HEAD+LENGTH-SEAT-HEIGHT, 3),
        'tip_to_motor_mm': min(c.distance(bolt, kept['M2C']) for bolt, nut in seats),
        'nut_to_motor_mm': min(c.distance(nut, kept['M2C']) for bolt, nut in seats),
        'motor_stop_area_at_outer_play_mm2': rear_stops,
        'order': 'Load nuts from +X, attach M2D to motor, fit MKS from -X, then close M2B.',
    }
    assert not (checks['clashes_mm3'] or checks['rear_nut_loading_mm3']
                or checks['front_access_before_M2B_mm3']), checks
    assert checks['tip_to_motor_mm'] >= .5 and checks['tip_beyond_nut_mm'] >= .5
    assert min(rear_stops) > 0
    assert checks['pocket_to_integral_ear_mm'] >= checks['min_outer_wall_mm']
    return remove, add, checks


if __name__ == '__main__':
    src = REF
    print(json.dumps(build(dict(c.leaves(src)))[2], indent=2))
