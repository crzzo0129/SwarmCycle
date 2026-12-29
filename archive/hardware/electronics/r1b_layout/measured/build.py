"""Measured pack trial in the unchanged R1B vehicle frame. All coordinates in mm."""
import json
import math
from pathlib import Path
from archive.hardware.r1b_fit.dock_wiring.geometry import report
from archive.hardware.r1b_fit.battery import design as previous
from ..inboard import build as ib

b,c,m=ib.b,ib.c,ib.m
HERE=Path(__file__).resolve().parent
SIZE=(38.,77.4,38.5)
X,Y,Z=51.3,4.,224.
LEFT,RIGHT=Y-SIZE[1]/2,Y+SIZE[1]/2
FRONT,TOP=X+SIZE[0],Z+SIZE[2]
BANDS=(-28.,16.)
STROKE=135.
END_X=90.
# X, height, radius of the centre line, section radius. Exit positions are hypothetical.
ROOTS={'Main A':(56.5,238.12,6.5,2.2),'Main B':(82.8,244.8,6.5,2.2)}
ROOTS.update({f'Balance {j+1}':(64+2*j,248+1.85*j,3.7,.7) for j in range(7)})


def moving_parts():
    out={'Body':c.box(X,LEFT,Z,*SIZE),'Pad':c.box(X,LEFT,Z-1,*SIZE[:2],1)}
    # A bridge under each band retains a continuous 2 mm floor.
    base=c.fuse(c.box(50.8,-43.5,219.6,39.2,87,3.4),
                c.box(49,-10,219.6,2,20,3.4),c.box(49,-10,223,1.5,20,11),
                *[c.box(51.5,t,219.7,37.9,3.9,2.6) for t in (-47.4,43.5)],
                *[c.box(u,y,223,6.5,t,3.5) for u in (52,81.5)
                  for y,t in [(LEFT-2.5,2.),(RIGHT+.3,.8)]])
    h=.7
    for y in BANDS:
        base=c.cut(base,c.box(48.5,y-.6,219,43,13.2,2),
                   c.box(FRONT,y-.6,220.9,2,13.2,4),c.box(X-3,y-.6,220.9,3,13.2,4))
        out[f'Band {y:+g}']=c.fuse(c.box(X-h,y,221-h,SIZE[0]+2*h,12,h),
            c.box(X-h,y,221,h,12,TOP-221+h),c.box(FRONT,y,221,h,12,TOP-221+h),
            c.box(X,y,TOP,SIZE[0],12,h),c.box(X+9,y,TOP+h,20,12,h))
    out['Tray']=base
    for k,(x,z,r,a) in ROOTS.items():
        out[k]=ib.rounded([(x,LEFT,z),(x,LEFT-r,z),(END_X,LEFT-r,z)],[r]).solid(a)
    return out


def gauge():
    # Hollow, open on top. Outer dimensions exactly match the measured body.
    return c.cut(c.box(0,0,0,*SIZE),c.box(1.6,1.6,1.6,SIZE[0]-3.2,SIZE[1]-3.2,SIZE[2]))


def slabs(parts):
    boxes={'Tray':[(50.8,-43.5,219.6,90,43.5,223),(51.5,-47.4,219.7,89.4,47.4,222.3),
                   (49,-10,219.6,51,10,234),(52,-37.2,223,88,43.8,226.5)]}
    for k,g in parts.items():
        if k=='Tray':
            continue
        if k!='Main B':
            boxes[k]=[tuple(round(q,6) for q in c.bb(g))]
            continue
        # Bound the curved elbow by depth strips. A single box fills the elbow's
        # empty corner, where the fixed MKS wire runs. The outer arc gives min X.
        x,z,r,a=ROOTS[k]
        depths=(0,3,5,7,r+a)
        boxes[k]=[(x+r-math.sqrt((r+a)**2-u*u),LEFT-v,z-a,END_X,LEFT-u,z+a)
                  for u,v in zip(depths,depths[1:])]
    return boxes


def sweep(boxes,play):
    return {f'{k} {i}':m.block((x,y-play,z-play,u+STROKE,v+play,w+play))
            for k,group in boxes.items() for i,(x,y,z,u,v,w) in enumerate(group)}


def old_fit(tray):
    # Identify actual stop faces on the baseline shape before using their separation.
    verts=b.mesh(tray)['v']
    xs,ys=[{round(x,4) for x in verts[j::3]} for j in (0,1)]
    assert {51.4,87.2}<=xs and {-37.2,37.2}<=ys
    return [dict(size_xyz_mm=(w,SIZE[1],h),excess_x_mm=round(w-(87.2-51.4),3),
                 excess_y_mm=round(SIZE[1]-74.4,3),
                 intersection_at_old_datum_mm3=round(c.common(tray,c.box(51.5,-38.7,223,w,SIZE[1],h)),4))
            for w,h in (SIZE[::2],SIZE[::-2])]


def fit(base,hashes):
    baseline=json.loads((ib.HERE/'checks.json').read_text('utf8'))
    assert hashes==baseline['inputs'] and not any(baseline['checks_mm3'].values())
    frame,pi,rev,labels,wires,dev,mounts,old_leads=base
    fixed=frame.copy()
    tray_id,=[k for k in fixed if k.startswith('MF-023:')]
    pack_id,=[k for k in fixed if k.startswith('MF-040:')]
    old=old_fit(fixed.pop(tray_id))
    fixed.pop(pack_id)
    # Keep the same stock connector allowances. Move just the rear leg of the DD line.
    pts,radii,r=ib.routes()['DD9015 feed']
    for point in pts:
        if point[0]==47.8:
            point[0]=47.47
    dd=ib.rounded(pts,radii).solid(r)
    leads=old_leads|{'DD9015 feed':dd}
    env=fixed|pi|rev|wires|dev|mounts|leads
    assert len(env)==sum(map(len,[fixed,pi,rev,wires,dev,mounts,leads]))
    # Compare the independent 80 mm gauge study in its own original pose.
    other,_=previous.make(b)
    other_case=dict(front_x_mm=c.bb(other)[3],strap_test_against_inboard_mm3=m.clashes(
        {'80 mm version':other,**dict(previous.trim_parts(b))},env|old_leads))
    parts=moving_parts()
    boxes=slabs(parts)
    # Check the bounds cover each body. Only the tray's slabs overlap.
    residual={}
    for k,group in boxes.items():
        g=parts[k]
        cover=c.fuse(*map(m.block,group)) if len(group)>1 else m.block(group[0])
        covered=c.common(g,cover)
        residual[k]=abs(c.vol(g)-covered)
    print('Coverage residual, mm3',residual,flush=True)
    assert max(residual.values())<m.EPS
    travel=sweep(boxes,0.)
    changed={'DD9015 feed':dd}|parts
    tests={
        'DD_vs_rest':m.clashes({'DD9015 feed':dd},{k:v for k,v in env.items() if k!='DD9015 feed'}),
        'moving_internal':m.clashes(parts),
        'installed':m.clashes(parts,env),
        'travel':m.clashes(travel,env),
        'travel_with_0.25_YZ':m.clashes(sweep(boxes,.25),env),
        'travel_with_0.40_YZ_contact_allowed':m.clashes(sweep(boxes,.4),env),
        'flywheel_disks':m.clashes({f'{i} {j}':c.cyl((4.8,j*(90+i*.5),186.55658),b.X,50.2,5.4)
                                   for i in range(-4,5) for j in (-1,1)},changed),
        'storage':m.clashes({'space':m.block((*ib.SPACE[:3],257,*ib.SPACE[4:]))},changed)}
    print('Tests',tests,flush=True)
    gaps={'body_to_frame':c.distance(parts['Body'],ib.p.one(fixed,'MF-022')),
          'body_to_R01':c.distance(parts['Body'],ib.p.one(fixed,'R01')),
          'body_to_DD':c.distance(parts['Body'],dd),
          'band_to_DD':min(c.distance(parts[f'Band {y:+g}'],dd) for y in BANDS),
          'DD_to_motor':min(c.distance(dd,g) for k,g in fixed.items() if k.startswith('D23:')),
          'DD_to_XT30':c.distance(dd,dev['XT30 DD9015 feed']),
          'tray_to_frame':c.distance(parts['Tray'],ib.p.one(fixed,'MF-022')),
          'tray_to_R02':c.distance(parts['Tray'],ib.p.one(fixed,'R02')),
          'tray_to_L02':c.distance(parts['Tray'],ib.p.one(fixed,'L02')),
          'main_A_sweep_to_fixed_A':c.distance(travel['Main A 0'],leads['Battery A']),
          'main_A_sweep_to_MKS':c.distance(travel['Main A 0'],leads['MKS feed']),
          'balance_sweep_to_XT30':min(c.distance(g,dev['XT30 '+t]) for t in ib.OUTLETS
                                    for k,g in travel.items() if k.startswith('Balance'))}
    bounds={k:[round(v,5) for v in c.bb(g)] for k,g in parts.items()}
    assert all(x>=-87 and y>=-72 and u<=90 and v<=72 and w<=308 for x,y,z,u,v,w in bounds.values())
    assert gaps['DD_to_XT30']<1e-5 and all(c.distance(parts[k],parts['Body'])<1e-5 for k in ROOTS)
    assert c.distance(parts['Pad'],parts['Tray'])<1e-5
    checks=dict(inputs=hashes,baseline=m.digest(ib.HERE/'checks.json'),
          original=old,other_M7=other_case,measured_xyz_mm=SIZE,exit_y_mm=LEFT,route_probes_x_z_R_r_mm=ROOTS,
          connector_and_service_loop_included=False,bounds_mm=bounds,stroke_x_mm=STROKE,
          sweep_boxes_mm=boxes,coverage_error_mm3=residual,threshold_mm3=m.EPS,
          fixed_object_count=len(env),checks_mm3=tests,gaps_mm=gaps,DD_points_mm=pts)
    print('Gaps',gaps,flush=True)
    assert not any(tests.values())
    save_checks(checks)
    fixed.update({tray_id:parts['Tray'],pack_id:parts['Body']})
    return (fixed,pi,rev,labels,wires,dev,mounts,leads),parts


def save_checks(checks):
    # Avoid truncating the last good result during regeneration.
    path=HERE/'checks.json'
    tmp=path.with_suffix('.json.tmp')
    report(tmp,checks)
    tmp.replace(path)


def main():
    fixed,old,power,hashes=m.load_context()
    pi,rev,labels,wires,_=m.lower()
    base,_,_=ib.components(fixed,old,power,pi,rev,labels,wires)
    return fit(base,hashes)


if __name__=='__main__':
    main()
