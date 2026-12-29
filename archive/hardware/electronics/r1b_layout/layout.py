"""Independent, unpowered fit study. Run from the project root, millimetres."""
import csv
import hashlib
import json
import sys
from itertools import combinations
from pathlib import Path

import numpy as np
from archive.hardware.r1b_fit import core as c
from archive.hardware.r1b_fit.battery.design import trim_parts
from archive.hardware.r1b_fit.dock_wiring.geometry import BOARD, report
from archive.hardware.r1b_fit.dock_wiring.routes import LEAD
from archive.hardware.r1b_fit.dock_wiring.split.harness import rounded, SAMPLES, cabin
from archive.hardware.r1b_fit.dock_wiring.split.reserve import cooling
from archive.hardware.r1b_fit.dock_wiring.split.verify import make_wires

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
SNAP = ROOT / 'tmp/kp08_install'
# The 209 placements and STEP files in SNAP use the 2026-12-20 assembly index.
SNAP_INDEX = HERE / 'baseline-2026-12-20.csv'
POWER = ROOT / 'tmp/electronics_fit/mjpower.step'
b = c.b
EPS = 1e-5
# Coordinates are in vehicle axes, not board-local axes. All wire/plug
# gauges are local. No complete harness, screwdrivers or bend radii implied.
GAUGES = {
    'Pi USB-C': (-39.3,26.5,304.6,-23.3,36.5,318.6),
    'Pi USB-A outer': (45.5,38.25,266.4,65.5,46.25,281.4),
    'USB elbow': (59,27,272,67,38.25,280),
    'USB rise': (59,27,280,67,35,327),
    'Battery rise': (62,-36,271,76,-20,332),
    'CAN drop': (-75,24,285,-64,32,329),
    'Power drop': (26,-64,286,41,-56,333),
    'PD 24V variant': (-83,-38,317,-39,21,339),
    'DC input': (-59,-68,318,-44,-38,332),
    'PD USB-C': (-57,21,318,-44,43,331),
    'CANable allowance': (-30,44,317,40,64,333),
    'CANable USB-C': (40,47,319,61,61,330),
    'CAN terminal': (-54,45,318,-30,63,332),
    'IMU reserve': (-11,6,312,11,18,321),
    'XT90 mate': (36,-43,318,61,-20,331),
    'XT30 bank clearance': (-34,-46,327.9,-18,-8,367),
    'JST switch lead': (13,-2,318,27,15,329),
    'Switch access': (16,-21,328.7,32,-10,362),
}
# x_min, y_min, width, length, four R2 corners
WINDOWS = {'Pi USB-C':(-42,23,22,17), 'USB rise':(57,24,14,14),
           'Battery rise':(59,-38,20,21), 'CAN drop':(-78,21,17,14),
           'Power drop':(23,-66,21,12)}
SUPPORTS = [(x,y) for x in (-31,33) for y in (-49,-5)]
RETIRE = {'MF-041','MF-042','MF-045','MF-046','MF-047'}


def block(limits):
    x,y,z,u,v,w = limits
    return c.box(x,y,z,u-x,v-y,w-z)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_context():
    """Use the STEP snapshot associated with the KP08 assembly, never the active CAD session."""
    sys.path.insert(0,str(SNAP))
    import whole_check as wc
    rows = json.loads((SNAP/'whole.json').read_text('utf8'))
    csv_path = SNAP_INDEX
    with csv_path.open(encoding='utf-8-sig') as fp:
        index = {r['装配实例']: r for r in csv.DictReader(fp)}
    assert len(rows) == len(index) == 209
    inputs, retained, old = {}, {}, {}
    for i,r in enumerate(rows):
        k = r['part']
        item = index[r['name']]
        assert item['件号'] == k and np.allclose(wc.placement(r)[:,3],
            [float(item[t+'_mm']) for t in 'XYZ'], atol=.001)
        file = SNAP / 'step' / (k+'.step')
        if k not in inputs:
            inputs[k] = digest(file)
        for j,s in enumerate(wc.load(str(file))):
            g = wc.transformed(s,wc.placement(r).ravel().tolist())
            if k in RETIRE:
                assert k not in old
                old[k] = g
            else:
                retained[f'{k}:{i}.{j}'] = g
    assert set(old) == RETIRE
    assert digest(POWER) == 'd12775696c2333004b0592f7714b927261c3a2b0c69c4165f934c2f868c0c4f6'
    # Drawing: board normal is local Y. XT90 facing +X, XT30s facing +Z.
    power = wc.transformed(wc.load(str(POWER))[0],[-1,0,0,1,0,0,1,-27,0,1,0,317])
    assert np.allclose(c.bb(power),[-34,-52,317,36,-2,329.1],atol=1e-4)
    print('Loaded 209 component instances',flush=True)
    return retained, old, power, dict(placements=digest(SNAP/'whole.json'),
        index=digest(csv_path), revB=digest(BOARD), mjpower=digest(POWER),
        step_set=hashlib.sha256(json.dumps(inputs,sort_keys=True).encode()).hexdigest())


def lower():
    # Same Pi datum as r1b_fit. Remove the obsolete standoffs and Rev B sample
    # wire stubs, leaving the true plugs, fasteners and split-mount leads.
    pi = {'Pi 5 PCB':c.cut(c.box(-42.5,27,247,85,1.8,56),
            *[c.cyl((x,27,z),b.Y,1.35,1.8) for x in (-39,19) for z in (250.5,299.5)]),
          'Active Cooler':c.box(-41.8,28.8,253.5,63.6,15,42.5),
          'GPIO':c.box(-35.4,28.8,247.96,50.8,2.5,5.08),
          'USB and RJ45':c.box(23.5,28.8,248,22,18.8,53),
          'Pi edge ports':c.box(-35.5,28.8,296.1,50,7.5,8.5)}
    rev, labels = {}, {}
    for i,(name,s) in enumerate(c.leaves(BOARD)):
        k = 'B'+str(i)
        if k not in SAMPLES:
            rev[k], labels[k] = s, name
    assert len(rev)==92 and 'XT30' in labels['B115']
    wires = make_wires()
    delta = {}
    for i in [1,2]:
        key = f'J2.{i}.cabin'
        z = 253.2-3.5*(i-1)
        top = 295+(.85 if i==1 else -.85)
        path = rounded([(84,0,top),(82,0,top),(51,23.45,top-10.25),
                        (-85,23.45,z),(-85,35.7,z)],[5,10,11.5])
        old = cabin('front',i)
        assert np.allclose(old.end,path.end) and np.allclose(old.start,path.start)
        delta[key] = round(path.length-old.length,4)
        wires[key] = path.solid(LEAD)
    return pi,rev,labels,wires,delta


def window(x,y,w,h):
    return c.fuse(c.box(x+2,y,307,w-4,h,6),c.box(x,y+2,307,w,h-4,6),
        *[c.cyl((u,v,307),b.Z,2,6) for u in (x+2,x+w-2) for v in (y+2,y+h-2)])


def deck(base):
    plate = c.cut(base,*[window(*pos) for pos in WINDOWS.values()])
    # Indicative insulating supports. No inferred hole pattern for PD or CANable.
    posts = {f'R2 support {i+1}':b.ring((x,y,312),b.Z,3,1.35,5)
             for i,(x,y) in enumerate(SUPPORTS)}
    pads = {f'PD rail {i+1}':c.box(x,-36,312,4,55,5) for i,x in enumerate((-79,-47))}
    pads.update({f'CAN rail {i+1}':c.box(x,45,312,4,18,5) for i,x in enumerate((-20,26))})
    return {'MF-047 trial':plate,**posts,**pads}


def clashes(a,others=None):
    pairs = combinations(a.items(),2) if others is None else (
        (lhs,rhs) for lhs in a.items() for rhs in others.items())
    return [[k,n,round(v,6)] for (k,g),(n,s) in pairs if (v:=c.common(g,s))>EPS]


def draw_sweep(sw):
    # MF-023 is not the wider M7 sample. Split off the tall front wall
    # before enclosing its continuous 135 mm travel in three conservative boxes.
    m = sw('MF-023')
    assert np.allclose(c.bb(m),[50.2,-48,219.5,90,48,268.2])
    low = c.box(50.2,-48,219.5,39.8,96,38.5)
    nose = c.box(87.2,-48,258,2.8,96,10.2)
    assert abs(c.vol(m)-c.common(m,low)-c.common(m,nose)) < EPS
    return {k:block([x,y,z,u+135,v,w]) for k,s in
        [('tray',low),('front lip',nose),('battery',sw('MF-040'))]
        for x,y,z,u,v,w in [c.bb(s)]}


def verify(fixed,old,pi,rev,wires,gauges,shelf):
    def sw(prefix):
        s, = [g for k,g in fixed.items() if k.split(':')[0]==prefix]
        return s
    current = pi | rev | wires | gauges | shelf
    air = cooling()
    assert len(current)==sum(map(len,[pi,rev,wires,gauges,shelf]))
    # Rev B is an imported, already mated assembly. Internal conductor and
    # connector solids overlap by construction. Check it against everything else.
    checks = {'new_to_vehicle':clashes(current,fixed),
        'board_to_others':clashes(rev,pi|wires|gauges|shelf),
        'between_changes':clashes(pi|wires|gauges|shelf),
        'drawer_135mm':clashes(draw_sweep(sw),current),
        'duct':clashes({k:air[k] for k in ['duct','intake']},fixed|current)}
    print('Static and drawer',checks,flush=True)
    # Rectangular swept limits, full withdrawal of the rigid housing only.
    limit = {}
    for i in (105,108,111,114,115):
        ext = list(c.bb(rev['B'+str(i)]))
        ext[int(i==115)] -= 12 if i==115 else 6
        limit['B'+str(i)] = block(ext)
    checks['plug_to_frame'] = clashes(limit,fixed|shelf|pi|gauges)
    old_wire = cabin('front',1).solid(LEAD)
    def screw_gap(w):
        return min(c.distance(w,s) for k,s in fixed.items() if k.startswith('M01:'))
    gaps = dict(usb_to_battery=c.distance(gauges['Pi USB-A outer'],sw('MF-040')),
        usb_rise_to_frame=c.distance(gauges['USB rise'],sw('MF-022')),
        front_before=screw_gap(old_wire),front_after=screw_gap(wires['J2.1.cabin']),
        front_to_mount=min(c.distance(wires[f'J2.{p}.cabin'],sw('R01')) for p in (1,2)),
        xt90_to_door=c.distance(gauges['XT90 mate'],sw('MF-049')),
        xt30_to_ceiling=c.distance(gauges['XT30 bank clearance'],sw('MF-048')),
        pd_to_shell=c.distance(gauges['PD 24V variant'],sw('MF-048')),
        board_to_ring=c.distance(rev['B0'],sw('MF-022')),
        washer_to_ring=c.distance(rev['B68'],sw('MF-022')),
        xt30_mated_to_mount=c.distance(rev['B115'],sw('R01')),
        xt30_withdrawal_to_mount=c.distance(limit['B115'],sw('R01')),
        terminal_to_frame=min(c.distance(limit['B'+str(i)],sw('MF-022')) for i in (105,108,111,114)),
        fan_to_header=c.distance(pi['Active Cooler'],rev['B1']))
    before = clashes({'old USB':c.box(45.5,30,267.8,20,16,13)}, {'battery':sw('MF-040')})
    baseline = wires | {f'J2.{i}.cabin':cabin('front',i).solid(LEAD) for i in [1,2]}
    before += clashes(baseline,old) + clashes(gauges,{'MF-047':old['MF-047']})
    # Separate sensitivity check. The wider M7 is NOT installed in this assembly.
    strap = trim_parts(b)[1][1]
    sensitivity = {'wider_M7_strap_to_USB_mm':c.distance(strap,gauges['Pi USB-A outer'])}
    print('Gaps',gaps,'plug test',checks['plug_to_frame'],flush=True)
    return dict(affected_pairs_mm3=checks, prior_overlaps_mm3=before, clearance_mm=gaps,
        not_installed=sensitivity,
        R02_fan_projection_open=round(1-c.common(air['fan'],sw('R02'))/c.vol(air['fan']),5))


def main():
    fixed,old,power,hashes = load_context()
    pi,rev,labels,wires,delta = lower()
    gauges = {'mjpower-ss r2':power}|{k:block(v) for k,v in GAUGES.items()}
    shelf = deck(old['MF-047'])
    result = verify(fixed,old,pi,rev,wires,gauges,shelf)
    report(HERE/'checks.json',dict(inputs=hashes,delta_J2_mm=delta,limits_mm=GAUGES,
        windows_xywh=WINDOWS,supports_xy=SUPPORTS,threshold_mm3=EPS,**result))
    if any(result['affected_pairs_mm3'].values()):
        raise ValueError('Check clashes in checks.json')
    return fixed,pi,rev,labels,wires,gauges,shelf


if __name__=='__main__':
    main()

