"""Inboard R1B study: all positions in the 209-instance CAD frame, in mm."""
import json
from pathlib import Path
from archive.hardware.r1b_fit.dock_wiring.geometry import report
from ..compact import build as p
from archive.hardware.r1b_fit.dock_wiring.routes import LEAD
from archive.hardware.r1b_fit.dock_wiring.split.harness import cabin,rounded
m,b,c=p.m,p.b,p.c
X,Y,Z=-84.,-52.,237.25

def pd_pose(body):
    return p.pose(body,(-61,-8.5,317),[[0,0,1],[0,1,0],[-1,0,0]],[X,Y+29.5,Z+22])

def buck():
    out={}
    for name in p.BUCK:
        limits=list(m.GAUGES[name])
        if name=='DC input': limits[1]=limits[4]-16
        if name=='PD USB-C': limits[4]=limits[1]+12
        out[name]=pd_pose(m.block(limits))
    out['Fan keepout']=c.cyl((X+22,Y+29,Z+22),b.X,17,14)
    return out

def supports():
    return {f'PD rail {z}': c.box(-87.2,Y+3,z,X+87.2,53,4) for z in (Z+2,Z+38)}

def rear(pin):
    t=pin-1
    y0=.85-1.7*t
    z=262.3-3.5*t
    x=-71.5+4*t
    y=16-3.5*t
    q=[(-94,y0,295),(x,y0,295),(x,y,295),(x,y,z),(-85,y,z),(-85,27.6,z)]
    return rounded(q,[5,5,5.5,5.5])

def left(pin):
    t=pin-1
    a=.85-1.7*t
    z=271.4-3.5*t
    y=-63.7+a
    return rounded([(0,-74,295+a),(0,y,295+a),(0,y,281.8+a*1.05),
                    (-63.3,-58.5,z+4),(-85.6,-58.5,z),
                    (-85.6,10,z),(-85,20,z),(-85,27.6,z)],[7.3,6,6,8,7,7])

def reroute():
    return {f'J{j}.{pin}.cabin':f(pin).solid(LEAD)
            for j,f in [(3,rear),(4,left)] for pin in [1,2]}


WINDOWS={'Pi plug':(-42,23,22,17),'Pi cord':(-66.5,7.5,10,12)}
PD_LEAD=([(-70,12.5,248.75),(-61.5,12.5,248.75),(-61.5,12.5,316),
          (-61.5,29.5,316),(-39.3,29.5,316)],[8,8,8],2.25)

def hood():
    # 9 mm outside height. Keep MF-047 mount at (-52.5,40) reachable.
    outer=c.fuse(c.box(-69,5,312,24,30,9),c.box(-46,20.5,312,29,22,9))
    inner=c.fuse(c.box(-67.5,6.5,311,24,27,8.5),c.box(-44.5,22,311,26,19,8.5))
    return c.cut(outer,inner)

def make_plate(plate):
    return c.cut(plate,*[m.window(*w) for w in WINDOWS.values()])


HERE=Path(__file__).resolve().parent
SPACE=(-82,-58,324,82,58,390)
# Name the four branch positions explicitly, not by unspecified PCB pin numbers.
OUTLETS={'DD9015 feed':(72,257),'MKS feed':(79,257),'J6 feed':(72,269),'Buck feed':(79,269)}
SLOTS=[(67.5,-53,250.5,16,6,25),(65,-53,229,18,6,12)]
DRAWER=[(50.2,-48,219.5,90,48,222.5),(50.2,-39.2,222.5,87.2,39.2,258),(87.2,-48,222.5,90,48,268.2)]


def routes():
    out=json.loads((HERE/'routes.json').read_text('utf8'))
    out['Pi power']=PD_LEAD

    for j,pts,q in [
 ('A',[(-12,-64,248),(-37,-64,248),(-37,-59,226),(-23,-59,226),(-7,-59,233),(70,-59,233),(70,-40.5,233)],[10,10,12,12,8]),
 ('B',[(-12,-64,257),(-49,-64,257),(-49,-65,217),(-27,-65,217),(-6,-65,235.5),(16,-65,235.5),(36,-65,232.5),(78,-65,232.5),(78,-40.5,232.5)],[16,16,12,12,16,16,11])]:
        out['Battery '+j]=(pts,q,2.2)
    # The bundle splits into two independent gauges at the end of its sleeve.
    for i in (-1,1):
        x=-76+1.18*i
        out[f'Buck wire {i}']=([(x,-22,286),(x,-26.16666667,282.875),(x,-63.8,282.875),(x,-63.8,257.25)],[7,7],1.1)
        out[f'J6 wire {i}']=([(-54.1,1,277+i*1.3),(-54.1,2,277+i*1.3),
                             (-54.1,7,277+i*2.5),(-54.1,8.8,277+i*2.5)],[5,5],1.3)
    return out


def front(s):
    return p.pose(s,(1,-27,317),[[-1,0,0],[0,0,1],[0,1,0]],[48,-71.5,257])


def components(original,old,power,pi,rev,labels,original_wires):
    fixed={k:s for k,s in original.items() if not k.startswith('MF-043:')}
    ring_id,=[k for k in fixed if k.startswith('MF-022:')]
    ring=original[ring_id]
    fixed[ring_id]=c.cut(ring,*[c.box(*args) for args in SLOTS])
    # Keep the original shank and the required outer limit of an alternate head.
    bolt='LB1:143.0'
    fixed[bolt]=c.cut(original[bolt],c.box(13,-61,252,10,4,12))
    assert abs(c.bb(fixed[bolt])[1]+57)<1e-5
    wires=original_wires|reroute()
    dev={n:m.block(p.LIMITS[n]) for n in ['CANable USB-C','CAN terminal','IMU reserve','Pi USB-A outer','Pi USB-C']}
    dev.update({'CANable allowance':p.port(m.block(m.GAUGES['CANable allowance'])),
                'mjpower-ss r2':front(power),'XT90':front(m.block(m.GAUGES['XT90 mate'])),
                'JST':c.box(23,-70.5,282,12,11,16)})
    dev.update({'XT30 '+n:c.box(x-3,-60.6,z-5.35,6,20.1,10.7) for n,(x,z) in OUTLETS.items()})
    dev.update(buck())
    mounts={'MF-047 windows':make_plate(old['MF-047']),'Cable hood':hood()}
    mounts.update({k:s for k,s in p.carriers(old['MF-047']).items() if k.startswith(('CAN','IMU'))})
    mounts.update({f'PDB support {x}':c.box(x-3,-73.5,232,6,2,50) for x in (16,80)})
    mounts.update(supports())
    spec=routes()
    paths={k:rounded(pts,radii) for k,(pts,radii,r) in spec.items()}
    leads={k:v.solid(spec[k][2]) for k,v in paths.items()}
    return (fixed,pi,rev,labels,wires,dev,mounts,leads),paths,spec


def fit(original,old,power,hashes,pi,rev,labels,original_wires):
    data,paths,spec=components(original,old,power,pi,rev,labels,original_wires)
    fixed,_,_,_,wires,dev,mounts,leads=data
    verify(fixed,original,hashes,lambda n:p.one(fixed,n),pi,rev,wires,dev,mounts,leads,paths,spec)
    return data


def verify(fixed,original,hashes,sw,pi,rev,wires,dev,mounts,leads,paths,spec):
    assert hashes==json.loads((p.HERE/'checks.json').read_text('utf8'))['inputs']
    revised=dev|mounts|leads
    incoming=pi|rev|wires|revised
    assert len(incoming)==sum(map(len,[pi,rev,wires,dev,mounts,leads]))
    # Certify disjoint slabs cover the original drawer before sweeping them.
    tray=sw('MF-023')
    residual=abs(c.vol(tray)-sum(c.common(tray,m.block(box)) for box in DRAWER))
    assert residual<m.EPS
    sweep={str(i):m.block([x,y,z,r+135,s,t]) for i,(x,y,z,r,s,t) in enumerate(DRAWER+[c.bb(sw('MF-040'))])}
    wheels={f'flywheel {i}':c.cyl((4.8,i,186.55658),b.X,50.2,5.4) for i in (-90,90)}
    flange=c.cyl((0,-29,257.95),b.Y,32,6)
    plugs={}
    for i in (105,108,111,114,115):
        lim=list(c.bb(rev[f'B{i}']))
        lim[int(i==115)]-=12 if i==115 else 6
        plugs[str(i)]=m.block(lim)
    space=m.block(SPACE)
    motion=m.block((*SPACE[:3],257,*SPACE[4:]))
    air=p.cooling()
    tests={
        'inboard_pairs':m.clashes(revised),
        'inboard_vs_vehicle':m.clashes(revised,fixed),
        'inboard_vs_Pi_RevB_magnet':m.clashes(revised,pi|rev|wires),
        'Pi_RevB_magnet_vs_vehicle':m.clashes(pi|rev|wires,fixed),
        'Pi_vs_RevB':m.clashes(pi,rev),
        'magnet_vs_control':m.clashes(wires,pi|rev),
        'magnet_pairs':m.clashes(wires),
        'RevB_plug_travel':m.clashes(plugs,pi|fixed|revised),
        'flywheels':m.clashes(wheels,incoming),
        'D37_disk':m.clashes({'disk':flange},revised),
        'cooling':m.clashes({k:air[k] for k in ('duct','intake')},fixed|incoming),
        'drawer_135':m.clashes(sweep,incoming),
        'cargo':m.clashes({'space':space},fixed|incoming),
        'cargo_front_175':m.clashes({'sweep':motion},{k:s for k,s in fixed.items() if not k.startswith('MF-049:')}|incoming)}
    print('Interference',tests,flush=True)
    ring=sw('MF-022')
    baseline=m.clashes(revised,{k:v for k,v in original.items() if k.startswith(('MF-022:','MF-043:','LB1:143.'))})
    surfaces={'PDB':('mjpower-ss r2',ring),'PD':('PD 24V variant',ring),
              'IMU':('IMU reserve',ring),'CAN':('CANable allowance',sw('L02'))}
    contact={k:[c.distance(s,dev[n]),c.distance(s,seat)] for k,s in mounts.items()
             for prefix,(n,seat) in surfaces.items() if k.startswith(prefix+' ')}
    links={k:['XT30 '+k] for k in OUTLETS}
    links.update({'Battery A':['XT90'],'Battery B':['XT90'],'Pi power':['PD USB-C','Pi USB-C'],
                  'CANable USB':['CANable USB-C','Pi USB-A outer']})
    for i in (-1,1):
        links[f'J6 wire {i}']=['J6 feed','B94' if i==-1 else 'B95']
        links[f'Buck wire {i}']=['Buck feed','DC input']
    ends={k:[c.distance(leads[k],incoming[n]) for n in names] for k,names in links.items()}
    limits={k:[round(x,4) for x in c.bb(s)] for k,s in revised.items()
            if k not in ('Pi power','Pi USB-C','Cable hood','MF-047 windows','MKS feed')}
    assert all(x>=-90 and y>=-77 and u<=90 and v<=77 and w<=308 for x,y,z,u,v,w in limits.values())
    # Exact edges of the rounded top plate, projected down onto the two boards.
    for k in ('mjpower-ss r2','PD 24V variant','XT90','DC input','PD USB-C','Fan keepout','JST'):
        x,y,z,u,v,w=limits[k]
        assert max(abs(x),abs(u))<=87 and max(abs(y),abs(v))<=72
    gaps={
        'plug_to_drawer':min(c.distance(dev['XT30 '+k],s) for k in OUTLETS for s in sweep.values()),
        'plug_to_window':min(c.distance(dev['XT30 '+k],ring) for k in OUTLETS),
        'DD_to_pack':c.distance(leads['DD9015 feed'],sw('MF-040')),
        'DD_to_motor':min(c.distance(leads['DD9015 feed'],s) for k,s in fixed.items() if k.startswith('D23:')),
        'PD_to_L02':c.distance(dev['PD 24V variant'],sw('L02')),
        'PD_to_tail_motor':c.distance(dev['PD 24V variant'],sw('M2C')),
        'PD_to_J4':min(c.distance(dev['PD 24V variant'],wires[f'J4.{i}.cabin']) for i in (1,2)),
        'PD_wire_to_board':c.distance(leads['Buck wire 1'],dev['PD 24V variant']),
        'PD_wire_to_ring':c.distance(leads['Buck wire 1'],ring),
        'battery_lead_to_flywheel':min(c.distance(leads[k],g) for k in ('Battery A','Battery B') for g in wheels.values()),
        'PDB_to_bolt':c.distance(dev['mjpower-ss r2'],fixed['LB1:143.0']),
        'cargo_port':c.distance(motion,sw('MF-048'))}
    changes={f'J{j}.{i}':round(fn(i).length-cabin(side,i).length,3)
             for j,fn,side in [(3,rear,'rear'),(4,left,'left')] for i in (1,2)}
    report(HERE/'checks.json',dict(inputs=hashes,threshold_mm3=m.EPS,checks_mm3=tests,
        original_interference_mm3=baseline,drawer_volume_residual_mm3=residual,
        MF022_cut_mm3=c.vol(p.one(original,'MF-022'))-c.vol(ring),slots_xyz_size=SLOTS,
        enclosure_mm=limits,feed_endpoints_xz=OUTLETS,contacts_mm=contact,ends_mm=ends,
        magnetic_wire_delta_mm=changes,gaps_mm=gaps,guide_length_mm={k:round(v.length,2) for k,v in paths.items()},
        routes=spec,windows=WINDOWS))
    print('Gaps',gaps,'ends',ends,flush=True)
    assert not any(tests.values())
    assert max(max(v) for v in list(contact.values())+list(ends.values()))<1e-4


def lateral_check(data):
    """Check rotating disks at the nine KP08 Y positions, not the tensioned belts."""
    fixed,pi,rev,labels,wires,dev,mounts,leads=data
    results=[]
    for i in range(-4,5):
        offset=i/2
        disks={f'wheel {sign}':c.cyl((4.8,sign*(90+offset),186.55658),b.X,50.2,5.4)
               for sign in (-1,1)}
        hits=m.clashes(disks,dev|mounts|leads|pi|rev|wires)
        gap=min(c.distance(g,disks['wheel -1']) for n,g in leads.items() if n.startswith('Battery'))
        results.append(dict(offset_mm=offset,battery_lead_gap_mm=gap,hits=hits))
    report(HERE/'wheel_positions.json',results)
    assert all(not r['hits'] for r in results)
    return results


def main():
    fixed,old,power,hashes=m.load_context()
    pi,rev,labels,wires,_=m.lower()
    data=fit(fixed,old,power,hashes,pi,rev,labels,wires)
    lateral_check(data)
    return data


if __name__=='__main__':
    main()
