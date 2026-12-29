"""SwarmCycle gate, CAN, IMU and DC/DC clamps. Vehicle axes and millimetres.

All threaded interfaces are separate brass heat-set inserts. Insert pockets
model the final installed OD, *not* the supplier's print / drilling pilot.
Use the actual insert drawing and a test coupon before making production bores.
"""
import json
import math
from pathlib import Path

from .reference import c, layout, clean, valid, guard, REF
from . import canable

b = c.b
X, Y, Z = b.X, b.Y, b.Z
NX, NZ = (-1, 0, 0), (0, 0, -1)
RIM = guard.FRAME
GATE = guard.GATE
CAPS = {2: (3.8, 2, 1.5), 2.5: (4.5, 2.5, 2), 3: (5.5, 3, 2.5)}
INSERTS = {2: (3.2, 2.5), 2.5: (3.8, 4), 3: (4.5, 4)}
PD_CASE = (58., 44.)
PD_PITCH = (48., 33.)
PD_GAP = .2  # per end, same allowance as the 59 mm trial


def offset(p, axis, d):
    return tuple(x + a*d for x, a in zip(p, axis))


def cap(p, axis, diameter, length):
    """p is the underside of a cylindrical head. Length excludes the head."""
    outer, h, key = CAPS[diameter]
    head = offset(p, axis, -h)
    bolt = c.fuse(c.cyl(head, axis, outer/2, h), c.cyl(p, axis, diameter/2, length))
    ring = []
    for j in range(6):
        t = math.pi * j / 3
        u, v = (a * key / math.sqrt(3) for a in (math.cos(t), math.sin(t)))
        q = iter((u, v))
        ring.append(tuple(x - .1*d if d else x + next(q) for x, d in zip(head, axis)))
    return c.cut(bolt, b.prism(ring, tuple(a*(.1 + h/2) for a in axis)))


def socket(new, seats, body, axis, model, bolt, insert, p, grip, d, length):
    """Insert sits flush with the receiving plastic face, screw turns in metal."""
    s = offset(p, axis, grip)
    od, depth = INSERTS[d]
    start = offset(s, axis, -.1)
    new[bolt] = cap(p, axis, d, length)
    new[insert] = b.ring(s, axis, od/2, d/2, depth)
    seats[bolt] = (insert, model, body)
    pocket = c.cyl(start, axis, od/2, depth+.1)
    pilot = c.cyl(start, axis, (d+.4)/2, max(depth, length-grip)+1.2)
    return c.cut(new[body], pocket, pilot)


def gate(new, seats):
    # Restore material removed by the 0.5 deep strip slots, keeper holes and
    # countersinks. Each boss projects 3 mm inwards and merges with the wall.
    for y in guard.SIDES:
        new[RIM] = c.fuse(new[RIM], c.box(87, y-4.35, 219.7, 3, 8.7, 47.6))
        for z in guard.LEVELS:
            key = f'{y:+d} {z:d}'
            # Blend a tangent between the boss and the inside return at |Y|=52.
            web = c.box(84, 51.9 if y>0 else -53, z-1.7, 4, 1.1, 3.4)
            new[RIM] = c.fuse(new[RIM], web, c.cyl((84,y,z), X, 5, 6))
            new[RIM] = socket(new, seats, RIM, NX, GATE,
                'Battery gate M3x8 '+key, 'Battery insert M3 '+key, (93,y,z), 3, 3, 8)
            lid = c.fuse(new[GATE], c.cyl((90,y,z), X, 3.45, 3))
            new[GATE] = c.cut(lid, c.cyl((89.9,y,z), X, 1.7, 3.2))


def can(new, seats):
    canable.module(new)
    for side, z in [('bottom', 279), ('top', 295)]:
        body = 'CAN cradle '+side
        new[body] = canable.rail(new,side)
        for x in canable.HOLES:
            key = f'{side} {x}'
            # The existing Ø2.8 clear bores remain. A flat seat at -52.3
            # places all four M2.5 caps below the outboard face of L02.
            new['L02'] = c.cut(new['L02'], c.cyl((x,-55.1,z), Y, 2.6, 2.8))
            # Retain the fork-side M2.5 boss and its original seating face.
            left = 3 if x < 0 else 4
            new[body] = c.fuse(new[body], c.box(x-left,-49,z-4,left+4,7,8))
            new[body] = socket(new, seats, body, Y, 'L02',
                'CAN M2.5x8 '+key, 'CAN insert M2.5 '+key, (x,-52.3,z), 3.3, 2.5, 8)


def imu(new, seats):
    for y in (-14.5, 14.5):
        new[RIM] = c.cut(c.fuse(new[RIM], c.cyl((52.5,y,302), Z, 2.75, 6)),
                         c.cyl((52.5,y,301.9), Z, 1.4, 6.2))
        new['IMU pocket'] = socket(new, seats, 'IMU pocket', NZ, RIM,
            f'IMU M2.5x10 {y}', f'IMU insert M2.5 {y}', (52.5,y,308), 6, 2.5, 10)


def pd(new, seats):
    # Fixed datum at the green input end. Only move the USB-side stop.
    length, width = PD_CASE
    y0, z0 = -52., 237.25
    y_end = y0 + length
    stop = y_end + PD_GAP
    lower = c.cut(new['PD lower cradle'], c.box(-90,stop,230,20,10,20))
    # Preserve the original relief over M2C and the 2 mm end wall.
    new['PD lower cradle'] = c.fuse(lower, c.box(-86,stop,z0,7,2,3.75))
    # The continuous back cover is held at the edges. The four nominal M3
    # holes are PCB references only. Retain the original plug keepouts.
    new['PD / base'] = c.box(-84,y0,z0,4,length,width)
    pcb = c.box(-80,y0,z0,1.6,length,width)
    drills = [c.cyl((-80.1, y0+(length+i*PD_PITCH[0])/2,
                    z0+(width+j*PD_PITCH[1])/2), X, 1.5, 1.8)
              for i in (-1,1) for j in (-1,1)]
    new['PD / PCB'] = c.cut(pcb, *drills)
    # Equalize the two attachment heights of each half. Retain the original
    # contact pads. Back-fill the narrow section over the upper vent opening.
    for label, body, y, old_z, z in [
            ('lower','PD lower cradle',-45,241,240.5),
            ('lower','PD lower cradle',-7,241,240.5),
            ('upper','PD upper keeper',-45,279.25,279.25),
            ('upper','PD upper keeper',-9,280.8,279.25)]:
        key = f'{label} {y}'
        solid = c.fuse(new[RIM], c.cyl((-90,y,old_z), X, 2.2, 2.8))
        if y == -9:
            solid = c.fuse(solid, c.cyl((-90,y,z), X, 3.5, 2.8))
        new[RIM] = c.cut(solid, c.cyl((-90.1,y,z), X, 1.15, 3))
        # The support thickness is 3.2. Restore the previous nominal tap
        # before modelling a flush Ø3.2 x 2.5 short insert with through relief.
        new[body] = c.fuse(new[body], c.cyl((-87.2,y,old_z), X, 1.1, 3.2))
        new[body] = socket(new, seats, body, X, RIM,
            'PD M2x5 '+key, 'PD insert M2 '+key, (-90,y,z), 2.8, 2, 5)


def check_pd_stops(new):
    """Probe the inside of each 2 mm stop, away from the corner radii."""
    lower = new['PD lower cradle']
    cover = new['PD / base']
    x0, y0, z0, x1, y1, z1 = c.bb(cover)
    assert abs(y1-y0-PD_CASE[0]) < 1e-5 and abs(z1-z0-PD_CASE[1]) < 1e-5
    assert abs(c.vol(cover)-(x1-x0)*(y1-y0)*(z1-z0)) < 1e-4  # unpierced back
    start, end = y0-PD_GAP, y1+PD_GAP
    for y in (start-2, end):
        gauge = c.box(-83,y,z0,4,2,3.75)
        assert abs(c.common(lower,gauge)-c.vol(gauge)) < 1e-5
    assert c.common(lower,c.box(-83,start,z0,4,end-start,3.75)) < 1e-5
    return round(end-start, 4)


def build(items):
    edited = (RIM, GATE, 'L02', 'CAN cradle bottom', 'CAN cradle top',
              'IMU pocket', 'PD lower cradle', 'PD upper keeper',
              'CANable USB-C', *(k for k in items if k.startswith(('PD / ',*canable.PREFIXES))))
    remove = set(edited) | {k for k in items if k.startswith((
        'Battery tapped strip ', 'Battery gate M3x8 ', 'Battery keeper M3x5 ',
        'CAN M2.5x12 ', 'IMU M2.5x10 ', 'PD M2x5 '))}
    assert len(remove)==57, sorted(remove)
    new = {k:items[k] for k in edited}
    seats = {}
    for run in (gate, can, imu, pd):
        run(new, seats)
    for k in edited:
        new[k] = clean(new[k])
    assert len(seats)==14 and len(new)==67
    invalid = [k for k, g in new.items() if not valid(g)]
    assert not invalid, invalid
    assert not (new.keys() & (items.keys() - remove))
    kept = {k:g for k,g in items.items() if k not in remove}
    checks = {
        'clashes_mm3': layout.clashes(new) + layout.clashes(new, kept),
        'seat_checks': len(seats),
        'CANable': canable.check(new|kept),
        'insert_envelopes_OD_length_mm': {str(d):list(ds) for d,ds in INSERTS.items()},
        'engagement_mm': {'M7': 4, 'CAN':4, 'PD':2.2, 'IMU':4},
        'CAN_cap_to_ring_mm': min(c.distance(g, new[RIM]) for k,g in new.items()
                                  if k.startswith('CAN M2.5x8')),
        'PD_upper_cap_to_rear_dock_mm': c.distance(new['PD M2x5 upper -9'], kept['MF-056B:0.0']),
        'PD_case_mm': list(PD_CASE),
        'PD_pcb_M3_pitch_mm': list(PD_PITCH),
        'PD_stops_clear_mm': check_pd_stops(new),
        'PD_plug_gaps_mm': {k:c.distance(new['PD lower cradle'],kept[k])
                            for k in ('DC input','PD USB-C')},
        'gate_tool_obstructions_mm3': layout.clashes({
            f'{y},{z}':c.cyl((93,y,z), X, 6, 55)
            for y in guard.SIDES for z in guard.LEVELS}, kept),
        'note':'Installed insert envelopes only. Check pilot size against selected hardware.',
    }
    assert not checks['clashes_mm3'] and not checks['gate_tool_obstructions_mm3'], checks
    for bolt, (insert, carrier, socket_body) in seats.items():
        for a, q in [(bolt, insert), (bolt, carrier), (insert, socket_body), (carrier, socket_body)]:
            assert c.distance(new[a], new[q]) < layout.EPS, (a, q)
    return remove, new, checks


if __name__ == '__main__':
    here = Path(__file__).resolve().parent
    _, _, result = build(dict(c.leaves(REF)))
    print(json.dumps(result, indent=2), flush=True)
    (here/'fittings_check.json').write_text(json.dumps(result,indent=2)+'\n', encoding='utf8')
