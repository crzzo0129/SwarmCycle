"""Under MF-047, mounted outboard of the two MF-022 side walls. Units mm."""
from pathlib import Path
import json
import math
from ..compact import build as p
from archive.hardware.r1b_fit.dock_wiring.geometry import report

m,b,c = p.m,p.b,p.c
HERE = Path(__file__).resolve().parent
SPACE = (-82,-58,324,82,58,390)
WINDOWS = {'Pi plug':(-42,23,22,17), 'Pi cord':(-49,56,9,10)}
BORE = (76,-56,278,7,11)  # cutter origin, radius, length along +Y
ROUTES = {
    'USB data':p.PATHS['USB data'],
    'XT90 battery lead': ([(2,-91.5,259.5),(29,-91.5,259.5),(29,-91.5,223),(29,-64.5,223),
                            (29,-64.5,278),(76,-64.5,278),(76,-32,278)], [14,13,13,14,14],5),
    'Converter DC': ([(-93,-120,254),(-102,-120,254),(-102,-91,241),(-102,116,241),
                     (-21,116,241),(26,116,254.5),(26,90,254.5),(5.5,90,254.5)], [8,10,11,12,10,10],2.75),
    'Pi power': ([(-105.5,89.5,253.5),(-118,89.5,253.5),(-118,89.5,213),(-66,89.5,213),
                  (-66,69,213),(-66,69,257),(-45,69,257),(-45,69,285),(-45,61,305),
                  (-45,61,316),(-45,31.5,316),(-39.3,31.5,316)], [9,9,9,9,8,8,8,8,7,5],2.25),
}


def left(shape):
    return p.pose(shape,(1,-27,317),[[1,0,0],[0,0,-1],[0,1,0]],[-58,-84,264])


def right(shape):
    return p.pose(shape,(-61,-8.5,317),[[0,-1,0],[0,0,1],[-1,0,0]],[-54,82,264])


def fit(original,old,power,hashes,pi,rev,labels,wires):
    # Keep the original part and its trial replacement separate. All the
    # clearance checks below use the replacement, except the explicit baseline.
    fixed=original.copy()
    key, = [k for k in fixed if k.startswith('MF-022:')]
    ring=original[key]
    fixed[key]=c.cut(ring,c.cyl(BORE[:3],b.Y,*BORE[3:]))
    tray=c.cut(old['MF-047'],*[m.window(*v) for v in WINDOWS.values()])
    cap=c.cut(c.box(-50,22,312,32,45,9),c.box(-48.4,23.5,311,29,42,8.5))
    mounts={'MF-047 two windows':tray,'Cable hood':cap,
            'PDB backing':c.box(-94,-79,238,71,2,52)}
    for x in (-90,-26):
        for z in (242,286):
            mounts[f'PDB spacer {x} {z}']=b.ring((x,-84,z),b.Y,3,1.35,5)
    for z in (244,280):
        mounts[f'PD rail {z}']=c.box(-81.5,77,z,55,5,4)
    mounts.update({k:v for k,v in p.carriers(old['MF-047']).items() if k.startswith(('CAN','IMU'))})
    dev={k:m.block(v) for k,v in p.LIMITS.items() if k not in ('Battery rise','Power drop')}
    dev.update({k:left(m.block(m.GAUGES[k])) for k in p.PDB})
    dev.update({k:right(m.block(m.GAUGES[k])) for k in p.BUCK})
    dev['mjpower-ss r2']=left(power)
    dev['CANable allowance']=p.port(m.block(m.GAUGES['CANable allowance']))
    dev['Fan keepout']=c.cyl((-54,104,264),b.Y,17,21)
    paths={k:p.rounded(pts,radii) for k,(pts,radii,r) in ROUTES.items()}
    leads={k:v.solid(ROUTES[k][2]) for k,v in paths.items()}

    def part(n):
        return p.one(fixed,n)
    revised=mounts|dev|leads
    existing=pi|rev|wires
    incoming=existing|revised
    assert len(incoming)==sum(map(len,[mounts,dev,leads,pi,rev,wires]))
    # Same geometry and transforms as the validated previous installation.
    prev=json.loads((p.HERE/'checks.json').read_text('utf8'))
    assert prev['inputs']==hashes and not any(prev['checks_mm3'].values())
    wheels={f'flywheel {i}':c.cyl((4.8,i,186.55658),b.X,50.2,5.4) for i in (-90,90)}
    oversize={n:c.cyl((4.8,i,186.55658),b.X,54.2,5.4) for n,i in zip(wheels,(-90,90))}
    disk=c.cyl((0,-29,257.95),b.Y,32,6)
    air=p.cooling()
    plug={}
    for i in (105,108,111,114,115):
        bounds=list(c.bb(rev[f'B{i}']))
        bounds[int(i==115)]-=12 if i==115 else 6
        plug[str(i)]=m.block(bounds)
    opened={n:g for n,g in fixed.items() if not n.startswith('MF-049:')}
    space=m.block(SPACE)
    move=m.block((*SPACE[:3],257,*SPACE[4:]))
    cable=leads['XT90 battery lead']
    before=c.common(cable,ring)
    removed=c.vol(ring)-c.vol(fixed[key])
    assert before>0 and abs(removed-3*math.pi*BORE[3]**2)<.001,(before,removed)
    tests={
        'revised_pairs':m.clashes(revised),
        'revised_vs_vehicle':m.clashes(revised,fixed),
        'revised_vs_Pi_RevB_wires':m.clashes(revised,existing),
        'Pi_RevB_wires_vs_vehicle':m.clashes(existing,fixed),
        'RevB_plug_travel':m.clashes(plug,pi|fixed|revised),
        'flange_D37':m.clashes({'disk':disk},revised),
        'flywheels':m.clashes(wheels,incoming),
        'flywheels_plus_4mm':m.clashes(oversize,incoming),
        'drawer_135mm':m.clashes(m.draw_sweep(part),incoming),
        'intake':m.clashes({k:air[k] for k in ('duct','intake')},fixed|incoming),
        'cargo_closed':m.clashes({'space':space},fixed|incoming),
        'cargo_front_175mm':m.clashes({'sweep':move},opened|incoming),
    }
    print('Interference',tests,flush=True)
    contacts={}
    for k,s in mounts.items():
        if k.startswith('MF-047'):continue
        target,seat=(
            ('mjpower-ss r2',mounts['PDB backing']) if k.startswith('PDB spacer') else
            ('PD 24V variant',fixed[key]) if k.startswith('PD rail') else
            ('CANable allowance',part('L02')) if k.startswith('CAN') else
            ('IMU reserve',fixed[key]) if k.startswith('IMU') else
            (None,tray) if k=='Cable hood' else (None,fixed[key]))
        contacts[k]=[c.distance(s,seat)]+([c.distance(s,dev[target])] if target else [])
    ends={k:[c.distance(leads[k],dev[n]) for n in pair] for k,pair in {
        'USB data':['Pi USB-A outer','CANable USB-C'],'XT90 battery lead':['XT90 mate'],
        'Converter DC':['XT30 bank clearance','DC input'],'Pi power':['PD USB-C','Pi USB-C']}.items()}
    arms=[g for n,g in fixed.items() if n.startswith('MF-054A:')]
    assert len(arms)==2
    def clearance(a,d):
        return min(c.distance(g,h) for g in a for h in d)
    g1=[dev['mjpower-ss r2'],dev['PD 24V variant']]
    electric={k:dev[k] for k in (*p.PDB,*p.BUCK,'mjpower-ss r2','Fan keepout')}
    gaps={
        'PDB_to_arm':clearance(g1[:1],arms),'PD_to_arm':clearance(g1[1:],arms),
        'backing_to_arm':clearance([mounts['PDB backing']],arms),
        'power_boards_to_flywheels':clearance(g1,wheels.values()),
        'power_routes_to_flywheels':clearance(list(leads.values())[1:],wheels.values()),
        'XT90_lead_to_modified_MF022':c.distance(cable,fixed[key]),
        'XT90_lead_to_battery':c.distance(cable,part('MF-040')),
        'Pi_lead_to_MF022':c.distance(leads['Pi power'],fixed[key]),
        'Pi_lead_to_hood':c.distance(leads['Pi power'],cap),
        'Pi_lead_to_plate':c.distance(leads['Pi power'],tray),
        'CAN_USB_to_ring':c.distance(dev['CANable USB-C'],fixed[key]),
        'CAN_terminal_to_ring':c.distance(dev['CAN terminal'],fixed[key]),
        'cargo_to_port':c.distance(move,part('MF-048'))}
    print('Contacts',contacts,ends,'gaps',gaps,flush=True)
    limits={k:[round(t,4) for t in c.bb(s)] for k,s in electric.items()}
    assert max(x[5] for x in limits.values())<=308
    report(HERE/'checks.json',dict(inputs=hashes,threshold_mm3=m.EPS,checks_mm3=tests,
        MF022=dict(original_XT90_intersection_mm3=before,removed_mm3=removed,
                   center_xz=[76,278],diameter=14,through_y=[-52,-49]),
        device_and_connector_limits_mm=limits,windows_xywh_mm=WINDOWS,cargo_mm=SPACE,
        gaps_mm=gaps,contact_mm=contacts,route_end_gaps_mm=ends,
        nominal_route_mm={k:round(v.length,2) for k,v in paths.items()},paths=ROUTES))
    assert not any(tests.values()),tests
    assert max(max(x) for x in list(contacts.values())+list(ends.values()))<.0001
    return fixed,pi,rev,labels,wires,dev,mounts,leads


def main():
    original,old,power,hashes=m.load_context()
    pi,rev,labels,wires,_=m.lower()
    return fit(original,old,power,hashes,pi,rev,labels,wires)


if __name__=='__main__':
    main()

