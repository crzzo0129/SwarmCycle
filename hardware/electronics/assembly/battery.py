"""Single-piece, open-front M7 cartridge. All dimensions are in mm.

The measured cell and 1 mm pad slide in towards -X on the bench. The long
side slot is open all the way to the entry so the connections never have to
pass through a hole. The original gate closes the mouth on the vehicle.
"""
from pathlib import Path
import json

from .reference import c, layout, measured, clean, valid, guard

TRAY = 'M7 / thin slide trial'
BODY = '38 x 77.4 x 38.5 mm'
DROP = {TRAY, 'Band -28', 'Band +16'}
LOAD = {BODY, 'Pad', *measured.ROOTS}
HERE = Path(__file__).resolve().parent

# Intersecting conservative stock slabs bound the continuous, unlocked sweep.
# The narrow lower section clears both tongues in the chassis opening.
STOCK = [
    (50.8, -43.5, 219.6, 90, 43.5, 223),
    (51.5, -47.4, 219.7, 89.4, -43.5, 222.3),
    (51.5, 43.5, 219.7, 89.4, 47.4, 222.3),
    (49, -37.7, 219.6, 50.8, 14.3, 257.6),
    (49, 9.0, 257.6, 50.8, 14.3, 265.4),
    (50.8, -37.7, 223, 89.5, -34.95, 265.4),
    (50.8, 43, 223, 89.5, 43.8, 226.8),
    (50.8, 43, 226.8, 89.5, 44.0, 265.4),
    (50.8, -34.95, 262.95, 89.5, 43, 265.4)
]


def make_tray():
    # Print with the open end upwards (+X up). The open roof slot and side
    # lead channel have no closing bridge and no trapped support material.
    tray = clean(c.fuse(*(layout.block(bounds) for bounds in STOCK)))
    # Preserve radiused corners of the back of the slot, avoiding the lead
    # roots and the top of the actual pack. The entry has no crosspiece.
    cable = guard._round(c.box(53.15, -39, 233, 38, 6, 28.25),
                         lambda x,y,z,u,v,w: 1.3 if v-y>5 and x<54 else 0)
    roof = guard._round(c.box(60.5, -21, 261, 31, 49, 6),
                        lambda x,y,z,u,v,w: 5 if w-z>5 and x<61 else 0)
    tray = clean(c.cut(tray, cable, roof))
    # Ease the leading edges of the upper lips and both exits of the wires.
    tray = guard._round(tray, lambda x,y,z,u,v,w:
        2.0 if x==u==89.5 and w-z>2 and y in (-21,28) else
        1.1 if x==u==89.5 and v-y>2 and z in (233,261.25) else 0)
    tray = guard._round(tray, lambda x,y,z,u,v,w:
        .45 if y==v and y in (-37.7,-34.95) and x>53 and z in (233,261.25) and u-x>15 else
        .4 if z==w==262.95 and y==v and y in (-21,28) and u-x>10 else
        .35 if x==u==89.5 and y==v==43 and w-z>20 else
        .35 if x==u==90 and z==w==223 and v-y>60 else 0)
    assert valid(tray), 'Tray must be one valid solid'
    return tray


def sweep(bounds, start, end, play=0., loaded=False):
    """Continuous +X translation. Optional extra float of pack in the drawer."""
    out = {}
    for k, group in bounds.items():
        for i, (x,y,z,u,v,w) in enumerate(group):
            if loaded:
                x -= .5
                u += 1.7  # up against gate with tray shifted .25 aft
                y -= .25
                v += .30
                w += .45
            out[f'{k} {i}'] = layout.block((x+start,y-play,z-play,u+end,v+play,w+play))
    return out


def rounded_lead(box):
    # Along +X the outer top corner of the main lead follows its jacket
    # radius. A rectangular corner there would intersect the fixed MKS cable.
    _,y,_,_,_,z = c.bb(box)
    return guard._round(box, lambda a,b,d,e,f,h:
                        2.2 if e-a>10 and abs(b-y)<1e-4 and abs(d-z)<1e-4 else 0)


def check(installed):
    """Repeat on final STEP leaves to include all revised fasteners and forks."""
    tray = installed[TRAY]
    gate = installed[guard.GATE]
    body = installed[BODY]
    load = {k:installed[k] for k in sorted(LOAD)}
    other = {k:v for k,v in installed.items() if k not in LOAD | {TRAY}}
    obstacles = {k:v for k,v in other.items() if not guard.removable(k)}
    assert 'MKS feed' in obstacles and 'MF-055A:118.0' in obstacles
    boxes = measured.slabs(load)
    del boxes['Tray']
    leads = {k:g for k,g in boxes.items() if k in measured.ROOTS}
    # Verify each simplified enclosure is conservative on these exact solids.
    residual = {k:abs(c.vol(c.cut(g,*[layout.block(b) for b in boxes[k]])))
                for k,g in load.items()}
    residual[TRAY] = abs(c.vol(c.cut(tray,*map(layout.block,STOCK))))
    residual['Main A rounded'] = abs(c.vol(c.cut(load['Main A'],
        rounded_lead(layout.block(boxes['Main A'][0])))))
    assert max(residual.values())<layout.EPS, residual

    # The carrier is loaded on the bench from +50 mm outside its front.
    # With the gate off, check rails and load as separate continuous sweeps.
    # The same lead path remains in the side channel when pulling the pack.
    stroke = sweep({'Tray':STOCK},-.25,135,.4)
    cargo = sweep(boxes,-.25,135,.4,True)
    cargo['Main A 0'] = rounded_lead(cargo['Main A 0'])
    lead_through_gate = sweep(leads,-.25,20,.4,True)
    tests = {
        'static':layout.clashes({TRAY:tray},other|load),
        'bench_load_50_mm':layout.clashes(sweep(boxes,0,50),{TRAY:tray}),
        'lead_slot_all_float':layout.clashes(sweep(leads,0,50,loaded=True),{TRAY:tray}),
        'gate_leads_plus_20_mm':layout.clashes(lead_through_gate,{guard.GATE:gate}),
        'tray_rail_stroke':layout.clashes(stroke,obstacles),
        'pack_pad_lead_stroke_with_float':layout.clashes(cargo,obstacles),
    }
    assert not any(tests.values()), tests
    # Probe physical stops at clearance and 0.10 beyond, including all
    # corners of the drawer's lateral/vertical play at each chassis stop.
    hard = {}
    for k,t in [('L02',-.25),('R02',-.25),(guard.GATE,.4)]:
        target = installed[k]
        d = c.distance(tray,target)
        v = min(c.common(c.move(tray,t+(.1 if t>0 else -.1),y,z),target)
                for y in (-.4,.4) for z in (-.4,.4))
        assert abs(d-abs(t))<1e-4 and v>.5, (k,d,v)
        hard[k] = dict(gap_mm=d,overrun_min_mm3=round(v,4))

    main_gap = {
        line: {other: c.distance(cargo[line],installed[other])
               for other in ('MKS feed','Battery A','Battery B',guard.FRAME)}
        for line in ('Main A 0','Main B 2','Main B 3')}
    assert min(main_gap['Main A 0'][k] for k in ('MKS feed','Battery A','Battery B'))>.8
    assert main_gap['Main B 2']['MKS feed']>.55
    travel = {'rear':(-.5,0,0),'left':(0,-.25,0),'right':(0,.3,0),
              'roof':(0,0,.45),'gate':(1.45,0,0)}
    for k,vec in travel.items():
        barrier = gate if k=='gate' else tray
        assert abs(c.common(c.move(body,*vec),barrier))<layout.EPS, k
        assert c.common(c.move(body,*(t*1.1 for t in vec)),barrier)>1., k
    return dict(main_lead_clearance_mm=main_gap,tests_mm3=tests, cover_residual_mm3=residual,
                tray_stops=hard, pack_stop_offsets_xyz_mm=travel,
                tray_stroke_x_mm=[-.25,135], tray_play_yz_mm=.4,
                pack_gate_clearance_after_tray_at_front_mm=c.distance(c.move(body,.4),gate),
                main_A_to_MKS_at_combined_extremes_mm=c.distance(cargo['Main A 0'],installed['MKS feed']),
                tray_mm3=round(c.vol(tray),3),
                note='Rigid translational checks only. Hold pack on pad during service. '
                     'Trial-fit wire roots and plugs, print tolerances and actual wrapped pack.')


def build(items):
    assert DROP <= items.keys()
    add = {TRAY:make_tray()}
    installed = {k:g for k,g in items.items() if k not in DROP} | add
    return DROP.copy(), add, check(installed)


if __name__ == '__main__':
    result = check(dict(c.leaves(HERE/'SwarmCycle_Electronics.step')))
    (HERE/'battery_check.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf8')
    print(json.dumps(result,indent=2))

