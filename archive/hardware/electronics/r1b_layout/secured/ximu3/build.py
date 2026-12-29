"""Independent x-IMU3 housing fit on the R1B direct chassis. CAD units are mm."""
import math
import json
from pathlib import Path

from archive.hardware.r1b_fit import core as c
from archive.hardware.r1b_fit.battery.verify import printable
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.dock_wiring.split.harness import rounded
from ... import layout
from ...ring15.check import clean, valid
from .. import guard
from hardware.electronics.assembly import build as base, battery, fittings as f

HERE = Path(__file__).resolve().parent
b = c.b
X, Y, Z = 17, 13, 308    # plan centre, lowest face of the upside-down housing
RAIL = 'XI-01 bridge'
CASE = 'x-IMU3 housing GAUGE'
SLOT = 21.05  # near the outer rail of each eye, with 0.45 mm screw clearance
LIP = 18.65   # keep clear of the central body of the housing
SCREWS = [(X+i, Y+j) for i in (-8,8) for j in (-SLOT,SLOT)]
M3 = [(x, y) for x in (-52.5,52.5) for y in (-40,40)]
NZ = (0,0,-1)
DROP = {'Aux tie shelf','IMU pocket','IMU reserve','IMU isolating pad',
        *(f'IMU {kind} {y}' for kind in ('insert M2.5','M2.5x10') for y in (-14.5,14.5))}


def rect(x0,y0,x1,y1,z,h,r=0):
    g = c.box(x0,y0,z,x1-x0,y1-y0,h)
    if r:
        g = guard._round(g, lambda x,y,z,u,v,w: r if w-z>0.01 else 0)
    return g


def side(near,far,sign):
    return sorted((Y+sign*near,Y+sign*far))


def bridge(shelf, print_bore=False):
    # All lower surfaces print on one plane. Keep the original four tie pairs.
    stock = [shelf, rect(-56.5,39,56.5,46,Z,3,1.8),
             rect(-56.5,36, -48.5,45,Z,3,1.8), rect(48.5,36,56.5,45,Z,3,1.8),
             rect(-16,-26,47,-12.1,Z,4.8,2.5),
             rect(-16,38.1,47,45,Z,4.8,2.5),
             rect(-16,-22,-11,43,Z,5,1.5),
             rect(45,-22,49,0,Z,5,1.2),
             rect(45,29,49,44,Z,5,1.2)]
    # Keep a full opening at the USB and the two adjacent controls.
    for s in (-1,1):
        lo,hi = side(LIP,27.8,s)
        stock.append(rect(X-11,lo,X+11,hi,Z,4.8,.7))
        lo,hi = side(25.1,28.5,s)
        stock.append(rect(X-11,lo,X+11,hi,Z,8.75,.6))
        # Gussets stiffen both transverse bars without blocking the tie slots.
        lo,hi = side(28.1,30.8,s)
        stock.append(rect(-14,lo,46,hi,Z,8,.8))
    # M3 mounting flats on the tie shelf retain their original 2 mm grip.
    g = clean(c.fuse(*stock))
    drills = [c.cyl((x,40,307),b.Z,1.7,6) for x in (-52.5,52.5)]
    for x,y in SCREWS:
        drills += [c.cyl((x,y,Z-.1),b.Z,1.2,5.1),
                   c.cyl((x,y,Z+2.3),b.Z,1.5 if print_bore else 1.6,2.6)]
    return clean(c.cut(g,*drills))


def strap(sign):
    lo,hi = side(18.85,27.6,sign)
    g = rect(X-10.8,lo,X+10.8,hi,Z+9,2.2,1)
    return clean(c.cut(g,*[c.cyl((x,y,Z+8.9),b.Z,1.2,2.5)
                            for x,y in SCREWS if sign*(y-Y)>0]))


def gauge():
    # Bounding solids, not a replacement housing. Only the middle of each
    # eyelet bears on the rails. The original case screws stay assembled.
    g = rect(X-27.5,Y-18.5,X+27.5,Y+18.5,Z,13.5,4)
    for s in (-1,1):
        lo,hi = side(18,24.5,s)
        arm = rect(X-20.7,lo,X+20.7,hi,Z+4.8,4.2,2.3)
        lo,hi = side(18.45,22.5,s)
        arm = c.cut(arm,rect(X-13,lo,X+13,hi,Z+4.5,5,2))
        for dx in (-16.1,16.1):
            arm = c.fuse(arm,c.cyl((X+dx,Y+s*20.64,Z+.5),b.Z,2.9,12.5))
        g = c.fuse(g,arm)
    return clean(g)


def hexnut(x,y):
    pts = [(x+5.5/math.sqrt(3)*math.sin(i*math.pi/3),
            y+5.5/math.sqrt(3)*math.cos(i*math.pi/3),299.6) for i in range(6)]
    return c.cut(b.prism(pts,(0,0,2.4)),c.cyl((x,y,299),b.Z,1.5,4))


def design(items):
    new = {RAIL:bridge(items['Aux tie shelf']),CASE:gauge(),
           'XI-02 keeper A':strap(-1),'XI-02 keeper B':strap(1)}
    for j,(x,y) in enumerate(SCREWS,1):
        new[f'Insert M2 {j}'] = b.ring((x,y,Z+2.3),b.Z,1.6,1,2.5)
        new[f'Cap M2x10 {j}'] = f.cap((x,y,Z+11.2),NZ,2,10)
    for j,x in enumerate((-52.5,52.5),1):
        new[f'M3 nut {j}'] = hexnut(x,40)
        new[f'Cap M3x12 {j}'] = f.cap((x,40,311),NZ,3,12)
    # USB-C at 13.5 - 8.9 above support. Local wire centreline and Pi-end
    # gauge are assumptions pending verification of the chosen cable and Pi.
    new['USB-C head GAUGE'] = c.box(44.5,7,309.4,19,12,6.4)
    path = rounded([(63.5,13,312.6),(76,13,312.6),(76,33.25,312.6),
                    (76,33.25,292),(57,33.25,292),(57,33.25,281.4)],[10,10,9,9])
    new['USB lead GAUGE'] = path.solid(1.6)
    new['USB-A target GAUGE'] = c.box(45.5,29.25,266.4,14,8,15)
    return new


def near(g,items,limit=6):
    hits = {}
    for k,t in items.items():
        if c.broad(c.bb(g),c.bb(t),-limit):
            d = c.distance(g,t)
            if d<limit:
                hits[k] = d
    return dict(sorted(hits.items(),key=lambda kv:kv[1]))


def check(items,new):
    fixed = {k:s for k,s in items.items() if k not in DROP}
    assert DROP<=items.keys()
    failures = layout.clashes(new)+layout.clashes(new,fixed)
    print('Intersections',failures,flush=True)
    assert not failures, failures
    assert all(valid(s) for s in new.values())
    assert valid(bridge(items['Aux tie shelf'],True))
    assert c.distance(new[RAIL],new[CASE])==0
    for j in range(1,5):
        insert,bolt = new[f'Insert M2 {j}'],new[f'Cap M2x10 {j}']
        assert c.distance(bolt,insert)==c.distance(new[RAIL],insert)==0
        assert c.distance(bolt,new['XI-02 keeper '+('A' if j%2 else 'B')])==0
    for j,letter in enumerate('AB',1):
        assert c.distance(new[CASE],new[f'XI-02 keeper {letter}'])==0
        assert c.distance(new[f'M3 nut {j}'],fixed[f.RIM])==0
        assert c.distance(new[f'Cap M3x12 {j}'],new[RAIL])==0
    assert all(c.distance(new[k],new[n])==0 for k,n in [
        (CASE,'USB-C head GAUGE'),('USB-C head GAUGE','USB lead GAUGE'),
        ('USB lead GAUGE','USB-A target GAUGE')])
    # Independent full size envelope checks include the manual's rounding.
    box = c.box(X-27.5,Y-25,Z,55,50,14)
    assert not layout.clashes({'unit':box},fixed)
    off = {k:g for k,g in fixed.items() if k!='MF-047'}
    tips = {f'Bit {x} {y}':c.cyl((x,y,321.21 if (x,y) in SCREWS else
                313.01 if y<0 else 314.01),b.Z,2.3,55) for x,y in SCREWS+M3}
    tools = layout.clashes(tips,off|new)
    print('Tools',tools,flush=True)
    assert not tools
    old = c.box(25,-25,281,55,50,14)
    rejected = layout.clashes({'under front beam':old},fixed)
    # Vertical lift of the released sensor. Its two eyes have no undercuts.
    lifted = c.fuse(rect(X-27.5,Y-18.5,X+27.5,Y+18.5,Z,70,4),
                    rect(X-20.7,Y-24.5,X+20.7,Y+24.5,Z+4.8,70,2))
    lift = layout.clashes({'lift':lifted},off|{RAIL:new[RAIL]})
    print('Lift',lift,flush=True)
    assert not lift
    # No need to assume the fine contour of the tray. Enclose the whole
    # loaded carriage at full play, extending through 135 mm extraction.
    travel = {}
    for k in battery.LOAD | {battery.TRAY}:
        x,y,z,u,v,w = c.bb(items[k])
        # The battery can rise 0.45 mm inside the tray, the tray itself
        # only moves 0.4 mm vertically in the guides.
        upper = w + (.4 if k==battery.TRAY else .85)
        travel[k] = layout.block((x-.75,y-.7,z-.4,u+136.7,v+.7,upper))
    sweep = layout.clashes(travel,new)
    assert not sweep
    free = off|{k:s for k,s in new.items() if not k.startswith('USB')}
    plug = c.box(44.5,7,309.4,31,12,6.4)
    insertion = layout.clashes({'USB-C release 12':plug},free)
    assert not insertion
    # Check the slot is clear of the shaft and the outer bar cannot pass
    # between the two keeper contact faces without moving the keeper.
    screws = [new[f'Cap M2x10 {j}'] for j in range(1,5)]
    shaft_gap = min(c.distance(s,new[CASE]) for s in screws)
    assert shaft_gap>=.44
    assert abs(c.vol(new['XI-02 keeper A'])-c.vol(new['XI-02 keeper B']))<1e-5
    clearance = min(c.distance(g,new['USB-A target GAUGE']) for g in travel.values())
    assert clearance>=.54
    return dict(changes_vs_vehicle_mm3=failures,old_position_conflicts_mm3=rejected,
                battery_135mm_sweep_mm3=sweep,usb_c_12mm_sweep_mm3=insertion,
                battery_sweep_to_usb_a_mm=clearance,
                m2_to_case_mm=shaft_gap,
                m2_head_to_lid_mm=c.distance(new['Cap M2x10 1'],items['MF-047']),
                insert_wall_mm=round(SLOT-LIP-1.6,2),
                case_to_original_parts_rounded_size_mm=near(box,fixed,10),
                original_parts_near_new_mm={k:near(new[k],fixed) for k in
                [RAIL,CASE,'USB-C head GAUGE','USB lead GAUGE','USB-A target GAUGE']},
                tool_obstructions_mm3=tools,lift_obstructions_mm3=lift)


def run():
    original = dict(c.leaves(base.STEP))
    assert len(original)==351
    new = design(original)
    result = check(original,new)
    result.update(source_sha256=base.sha(base.STEP),source_objects=len(original),
                  removed=sorted(DROP),added=len(new),print_mesh={},exports=[])
    export.COL.update(bridge='128B8A',cap='A9BCC9',imu='F59934',strap='376485',probe='E5532F')
    for code,title,g in [('XI-01',RAIL,bridge(original['Aux tie shelf'],True)),
                         ('XI-02','XI-02 keeper',new['XI-02 keeper A'])]:
        size = [round(v-u,4) for u,v in zip(c.bb(g)[:3],c.bb(g)[3:])]
        result['print_mesh'][code] = dict(size_mm=size,volume_mm3=round(c.vol(g),4),
            **printable(HERE/(code+'.stl'),g))
        result['exports'].append(export.write(HERE/(code+'.step'),
                      {'Trial parts':[(title+' PRINT',g,'bridge')]},purpose='Pilot holes'))
    groups = {'Carrier':[],'Sensor reference':[],'Fasteners':[],'USB space':[]}
    for k,g in new.items():
        group,color = (('Carrier','bridge') if k==RAIL else
                       ('Carrier','strap') if k.startswith('XI-02') else
                       ('Sensor reference','imu') if k==CASE else
                       ('USB space','probe') if k.startswith('USB') else
                       ('Fasteners','bush' if k.startswith('Insert') else 'cap'))
        groups[group].append((k,g,color))
    target = HERE/'R1B-xIMU3.step'
    palette = base.groups(original)[0]
    groups['Vehicle reference'] = []
    for k,g in original.items():
        if k in DROP:
            continue
        color = palette[k].lstrip('#')
        export.COL[color] = color
        groups['Vehicle reference'].append((k,g,color))
    result['exports'].append(export.write(target,groups,purpose='Direct, trial fit'))
    (HERE/'check.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n','utf8')
    print(result['exports'],flush=True)


if __name__=='__main__':
    run()
