"""Isolated R02 and long-bolt fit study. No changes to the production assembly.

Run from the project root with
python -B -m archive.hardware.electronics.r1b_layout.secured.nut_trial.make_stack
"""
import hashlib
import json
import math
import re
from pathlib import Path

from archive.hardware.electronics.r1b_layout import layout
from archive.hardware.electronics.r1b_layout.ring15.check import valid
from archive.hardware.r1b_fit import core as c
from archive.hardware.r1b_fit.dock_wiring import export

b = c.b
HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / 'R1B-secured.step'
STEP = HERE / 'R02-nuts-trial.step'
AXES = [(-39, 250.5), (19, 250.5), (-39, 299.5), (19, 299.5)]
DROP = re.compile(r'B[456]\d /')
RIM = 'MF-022 / 15 mm integral rim'


def cylinder(axis, y0, y1, radius):
    return c.cyl((axis[0], y0, axis[1]), b.Y, radius, y1-y0)


def hexagon(axis, y, length, across_flats):
    r = across_flats / math.sqrt(3)
    return b.prism([(axis[0]+r*math.cos(i*math.pi/3), y,
                     axis[1]+r*math.sin(i*math.pi/3)) for i in range(6)], (0, length, 0))


def hardware(axis, stem):
    # From outer face of R02 towards the Pi underside, Y decreases.
    # Nuts and the full thread are checked at nominal cylindrical diameters.
    screw = c.fuse(cylinder(axis, 22.2, 52.2, 1.25), cylinder(axis, 52.2, 54.7, 2.25))
    screw = c.cut(screw, hexagon(axis, 53.6, 1.2, 2.0))
    yield stem + 'bolt M2.5x30 full thread', screw, '748EAC'
    for name, y in [('fork', 46.2), ('MAG4', 42.4), ('Pi inner', 29.2), ('Pi rear', 24.6)]:
        nut = c.cut(hexagon(axis, y, 2, 5), cylinder(axis, y-.1, y+2.1, 1.25))
        yield stem + 'nut ' + name, nut, 'D9A042'
    for name, y in [('fork 1', 48.6), ('fork 2', 48.2), ('MAG4 outer', 45.8),
                    ('MAG4 inner', 44.4), ('Pi inner', 28.8), ('Pi rear', 26.6)]:
        yield stem + 'washer ' + name, b.ring((axis[0], y, axis[1]), b.Y, 2.5, 1.35, .4), 'BACEDE'


def prepare(fork):
    cutters = []
    solids, colors = {}, {}
    for i, axis in enumerate(AXES, 1):
        # Check that the annular shoulder has full stock before drilling.
        probe = cylinder(axis, 49, 55, 3.25)
        assert abs(c.common(probe, fork) - c.vol(probe)) < 1e-5
        cutters.extend([cylinder(axis, 48.9, 55.1, 1.45), cylinder(axis, 52.2, 55.1, 2.6)])
        for label, solid, color in hardware(axis, f'N{i} / '):
            solids[label], colors[label] = solid, color
    solids['R02'] = c.cut(fork, *cutters)
    colors['R02'] = '879CAD'
    assert all(valid(shape) for shape in solids.values())
    return solids, colors


def verify(new, kept):
    # The revised fork removes material only. Test its new fasteners against
    # one another and against the other 328 entries from the source STEP.
    conflicts = layout.clashes(new) + layout.clashes(
        {k: v for k, v in new.items() if k != 'R02'}, kept)
    if conflicts:
        raise ValueError(conflicts)
    board, = [n for n in kept if n.startswith('B0 /')]
    report = []
    for i, axis in enumerate(AXES, 1):
        prefix = f'N{i} / '
        bolt = new[prefix+'bolt M2.5x30 full thread']
        nuts = [v for k, v in new.items() if k.startswith(prefix+'nut')]
        # Verify seating on both PCB faces and the two mechanical hard stops.
        chain = [bolt, new['R02'], new[prefix+'washer fork 1'], new[prefix+'washer fork 2'],
                 new[prefix+'nut fork'], new[prefix+'washer MAG4 outer'], kept[board],
                 new[prefix+'washer MAG4 inner'], new[prefix+'nut MAG4']]
        inner = [new[prefix+'nut Pi inner'], new[prefix+'washer Pi inner'], kept['Pi 5 PCB'],
                 new[prefix+'washer Pi rear'], new[prefix+'nut Pi rear']]
        for seq in [chain, inner]:
            assert all(c.distance(a, z) < 1e-5 for a, z in zip(seq, seq[1:]))
        assert all(c.distance(bolt, nut) < 1e-5 for nut in nuts)
        assert c.distance(inner[0], chain[-1]) == 11.2
        assert c.distance(kept['Pi 5 PCB'], kept[board]) == 16
        # Check the complete sweep of the nuts as they turn about the bolt.
        envelope = b.ring((axis[0], 29.2, axis[1]), b.Y, 5/math.sqrt(3), 1.25, 15.2)
        env_hits = layout.clashes({'turning nut': envelope}, kept)
        if env_hits:
            raise ValueError(env_hits)
        report.append(dict(
            xz_mm=axis, radial_pi_hole_mm=c.distance(bolt, kept['Pi 5 PCB']),
            radial_MAG4_hole_mm=c.distance(bolt, kept[board]),
            tip_to_R01_mm=c.distance(bolt, kept['R01']),
            head_to_frame_mm=c.distance(bolt, kept[RIM]),
            nut_to_cooler_mm=min(c.distance(n, kept['Active Cooler']) for n in nuts),
            turning_nut_to_cooler_mm=c.distance(envelope, kept['Active Cooler']),
            contacts_checked=len(chain)+len(inner)-2+len(nuts)))
    return dict(axes=report, retained_entries=len(kept), replacement_entries=len(new),
                collision_threshold_mm3=layout.EPS, clashes=conflicts,
                spacing_mm=dict(PCB_gap=16, MAG4_to_fork=3.2, between_inner_nuts=11.2),
                hardware_per_axis=dict(full_thread_M2_5x30=1, hex_nut_AF5_H2=4,
                                       washer_OD5_ID2_7_T0_4=6),
                scope='Static nominal CAD geometry. Nut rotation near the cooler is checked, '
                      'not wrench access, board electronics, preload, tolerances, or wire motion.')


def main():
    sha = hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    assert sha == json.loads((HERE.parent/'roundtrip.json').read_bytes())['sha256']
    source = dict(c.leaves(SOURCE))
    kept = {k: g for k, g in source.items() if k != 'R02' and not DROP.match(k)}
    assert len(kept) == len(source)-31
    new, colors = prepare(source['R02'])
    report = verify(new, kept)
    report['source_sha256'] = sha
    print(json.dumps(report, indent=2), flush=True)
    out = [dict(n=k, c='#'+colors[k], g='frame' if k == 'R02' else 'nut', **b.mesh(g))
           for k, g in new.items()]
    (HERE/'stack.json').write_text(json.dumps(out, separators=(',', ':')), encoding='utf8')
    # The local STEP contains the actual two board envelopes, cooler and fork.
    page = (HERE.parent/'index.html').read_text(encoding='utf8')
    rows, _ = json.JSONDecoder().raw_decode(page.split('const data=', 1)[1])
    groups = {'R02': [('R02', new['R02'], colors['R02'])], 'Pi 5 and MAG4 Rev B': [],
              'Nut-fastened stack': [(k, g, colors[k]) for k, g in new.items() if k != 'R02']}
    for row in rows:
        if row['g'] == 'pi' and row['n'] in kept:
            k = row['n']
            groups['Pi 5 and MAG4 Rev B'].append((k, kept[k], row['c'][1:]))
    for records in groups.values():
        for _, _, rgb in records:
            export.COL[rgb] = rgb
    report['roundtrip'] = export.write(STEP, groups, purpose='R02 mechanical fit only')
    (HERE/'check.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf8')
    print(report['roundtrip'])


if __name__ == '__main__':
    main()
