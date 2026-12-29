"""Compact R1B electrical fit. From root: python -B -m archive.hardware.electronics.r1b_layout.compact.build"""
import json
from pathlib import Path

import numpy as np
from OCP.gp import gp_Trsf
from archive.hardware.r1b_fit.dock_wiring.geometry import report
from archive.hardware.r1b_fit.dock_wiring.split.harness import rounded
from archive.hardware.r1b_fit.dock_wiring.split.reserve import cooling
from .. import layout as m

b,c = m.b,m.c
HERE = Path(__file__).resolve().parent
CACHE = m.ROOT/'tmp/electronics_fit/compact_mesh.json'
STEP = HERE/'R1B-compact.step'
W = {'Pi USB-C':(-42,23,22,17), 'Battery':(67,-38,17,20), 'Power':(-44,-66,20,12)}
PDB = ('XT90 mate','XT30 bank clearance','JST switch lead','Switch access')
BUCK = ('PD 24V variant','DC input','PD USB-C')
LIMITS = {
    'CANable USB-C':(34,-39.5,280,55,-28.5,294),
    'CAN terminal':(-55,-45,278,-36,-33,296),
    'IMU reserve':(46.5,-11,291,58.5,11,300),
    'Battery rise':(69,-36,271,82,-21,330),
    'Power drop':(-42,-64,283,-26,-56,334),
    'Pi USB-A outer':m.GAUGES['Pi USB-A outer'],
    'Pi USB-C':m.GAUGES['Pi USB-C'],
}
SPACE = (-38,-15,326,82,59,388)
# Local lead centre lines, corner radii, radius of circular cable gauge.
PATHS = {
    'USB data': ([(55,-34,287),(64,-34,287),(64,-15,276),(64,38.25,276)], [8,10],2.5),
    'Battery elbow': ([(58,-62,361.5),(76,-62,361.5),(76,-29,361.5),(76,-29,330)], [14,14],5),
    'Pi power': ([(-75,62,335.5),(-75,70,335.5),(-50,70,335.5),(-50,31.5,315.5),
                 (-39.3,31.5,315.5)], [7,9,8],2.25),
}


def pose(s,center,rot,target):
    r = np.asarray(rot,float)
    assert np.allclose(r.T @ r,np.eye(3)) and np.linalg.det(r)>0
    transform = gp_Trsf()
    transform.SetValues(*np.c_[r,target-r@center].ravel().tolist())
    return b.BRepBuilderAPI_Transform(s,transform,True).Shape()


def side(s):
    return pose(s,(1,-27,317),[[1,0,0],[0,0,1],[0,-1,0]],[-2,-69.5,357])


def back(s):
    return pose(s,(-61,-8.5,317),[[0,0,1],[0,1,0],[-1,0,0]],[-82.5,10.5,346])


def port(s):
    return pose(s,(5,54,317),[[1,0,0],[0,0,-1],[0,1,0]],[-1,-31,287])


def devices(power):
    result = {k:m.block(g) for k,g in LIMITS.items()}
    result.update({k:side(m.block(m.GAUGES[k])) for k in PDB})
    result.update({k:back(m.block(m.GAUGES[k])) for k in BUCK})
    result['mjpower-ss r2'] = side(power)
    result['CANable allowance'] = port(m.block(m.GAUGES['CANable allowance']))
    result['Fan keepout'] = c.cyl((-60.5,10,346),b.X,17,21)
    for name,(pts,radii,rad) in PATHS.items():
        result[name] = rounded(pts,radii).solid(rad)
    return result


def carriers(base):
    parts = {'MF-047 three windows':c.cut(base,*[m.window(*x) for x in W.values()])}
    # These define attachment surfaces, not printable fasteners.
    for x in (-34,30):
        for z in (335,379):
            parts[f'PDB spacer {x} {z}'] = b.ring((x,-74.5,z),b.Y,3,1.35,5)
    for z in (326,362):
        parts[f'PD insulating rail {z}'] = c.box(-87.5,-17,z,5,55,4)
    parts['IMU shoe'] = c.box(46.5,-11,300,12,22,2)
    for x in (-24,18):
        # Fork-side contact back and two shallow lips, retaining arm not modelled.
        parts[f'CAN saddle {x}'] = c.fuse(c.box(x,-49,275,5,2,24),
            c.box(x,-47,275,5,15.5,2),c.box(x,-47,297,5,15.5,2))
    return parts


def one(fixed,part):
    s, = [g for n,g in fixed.items() if n.split(':')[0]==part]
    return s


def verify(fixed,pi,rev,wires,gauges,mounts,hashes):
    def sw(k):
        return one(fixed,k)
    incoming = pi|rev|wires|gauges|mounts
    assert len(incoming)==sum(map(len,(pi,rev,wires,gauges,mounts)))
    air = cooling()
    shutter = {k:g for k,g in fixed.items() if not k.startswith('MF-049:')}
    motion = m.block((*SPACE[:3],217,*SPACE[4:]))
    plug = {}
    for i in [105,108,111,114,115]:
        limits = list(c.bb(rev[f'B{i}']))
        limits[int(i==115)] -= 12 if i==115 else 6
        plug[str(i)] = m.block(limits)
    # Bearings and drive parts are retained as in the original snapshot. Check
    # an extra full disk to cover all phases of the nearest output flange.
    disk = c.cyl((0,-29,257.95),b.Y,32,6)
    assert np.allclose(c.bb(sw('D37'))[:3],[-32,-48,225.95])
    tests = {
        'new_pairs':m.clashes(gauges|mounts),
        'volume_closed':m.clashes({'space':m.block(SPACE)},fixed|incoming),
        'volume_open_135mm':m.clashes({'sweep':motion},shutter|incoming),
        'drawer_135mm':m.clashes(m.draw_sweep(sw),incoming),
        'flange_disk':m.clashes({'disk':disk},gauges|mounts),
        'new_vs_Pi_RevB_wires':m.clashes(gauges|mounts,pi|rev|wires),
        'new_vs_vehicle':m.clashes(gauges|mounts,fixed),
        'RevB_plug_travel':m.clashes(plug,pi|fixed|gauges|mounts),
        'intake':m.clashes({k:air[k] for k in ('duct','intake')},fixed|incoming),
    }
    print('New positions',tests,flush=True)
    # Reuse the verified unchanged lower group only after checking input identity.
    original = json.loads((m.HERE/'checks.json').read_text('utf8'))
    assert hashes==original['inputs'] and not any(original['affected_pairs_mm3'].values())
    tests['Pi_RevB_wires_vs_vehicle'] = m.clashes(pi|rev|wires,fixed)
    tests['Pi_RevB_vs_wires'] = m.clashes(pi|rev,wires)
    tests['Pi_vs_RevB'] = m.clashes(pi,rev)
    contacts={}
    for n,s in mounts.items():
        if n.startswith('MF'):continue
        host = 'L02' if n.startswith('CAN') else 'MF-022' if n.startswith('IMU') else 'MF-048'
        device = next(k for k in ('mjpower-ss r2','CANable allowance','IMU reserve','PD 24V variant')
                      if k.startswith('mj' if n.startswith('PDB') else n.split()[0]))
        contacts[n] = [c.distance(s,sw(host)),c.distance(s,gauges[device])]
    print('Support distances',contacts,flush=True)
    links={}
    for name,end1,end2 in [('USB data','CANable USB-C','Pi USB-A outer'),
        ('Battery elbow','XT90 mate','Battery rise'),('Pi power','PD USB-C','Pi USB-C')]:
        links[name]=[c.distance(gauges[name],gauges[k]) for k in (end1,end2)]
    gaps={
        'CAN_to_D37_disk':c.distance(gauges['CANable allowance'],disk),
        'CAN_to_fork':c.distance(gauges['CANable allowance'],sw('L02')),
        'CAN_USB_to_ring':c.distance(gauges['CANable USB-C'],sw('MF-022')),
        'CAN_plug_to_ring':c.distance(gauges['CAN terminal'],sw('MF-022')),
        'USB_to_battery':c.distance(gauges['Pi USB-A outer'],sw('MF-040')),
        'USB_to_power_leads':min(c.distance(gauges['USB data'],gauges[k]) for k in ['Battery rise','Battery elbow']),
        'PDB_to_wall':c.distance(gauges['mjpower-ss r2'],sw('MF-048')),
        'PD_to_wall':c.distance(gauges['PD 24V variant'],sw('MF-048')),
        'power_gauge_to_shell':c.distance(gauges['Battery elbow'],sw('MF-048')),
        'Pi_power_to_floor':c.distance(gauges['Pi power'],mounts['MF-047 three windows']),
        'bay_to_door_opening':c.distance(motion,sw('MF-048')),
        'bay_to_fan_keepout':c.distance(m.block(SPACE),gauges['Fan keepout']),
    }
    print('Gaps',gaps,flush=True)
    report(HERE/'checks.json',dict(inputs=hashes,threshold_mm3=m.EPS,checks_mm3=tests,
        limits_mm=LIMITS,windows_xywh_mm=W,free_space_mm=SPACE,
        support_contacts_mm=contacts,cable_end_gaps_mm=links,gaps_mm=gaps,paths=PATHS))
    assert not any(tests.values()),'Clashes in checks.json'
    assert all(max(g)<1e-4 for g in list(contacts.values())+list(links.values())),(contacts,links)


def main():
    fixed,old,power,hashes = m.load_context()
    pi,rev,labels,wires,_ = m.lower()
    gauges = devices(power)
    mounts = carriers(old['MF-047'])
    verify(fixed,pi,rev,wires,gauges,mounts,hashes)
    return fixed,pi,rev,labels,wires,gauges,mounts


if __name__=='__main__':
    main()

