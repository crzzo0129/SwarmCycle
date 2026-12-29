"""Geometric verification, no energised hardware. Coordinates are mm in R1B."""
from assembly import *
from battery.verify import envelope
import csv
from itertools import combinations

MOVING={'21','23','28','37','38','39','40','41'}
def tension(ps,src):
    p={q.id:q.shape for q in ps}
    orig={q.id:q.shape for q in src}
    rows=[]
    fixed={k:s for k,s in p.items() if k not in MOVING|{'22'}}
    # Only pairs within 4 mm can close during a +/-4 mm translation.
    # A face fixed in X or Y cannot start a positive volume intersection.
    pairs=[]
    for k in sorted(MOVING):
        a=bb(p[k])
        bounds=(*a[:2],a[2]-4,*a[3:5],a[5]+4)
        for h,s in fixed.items():
            if broad(bounds,bb(s)) and distance(p[k],s)<=4.01:
                pairs.append((k,h))
    print('travel near pairs',pairs,flush=True)
    z0=b.DRIVE_Z
    for j in range(-8,9):
        dz=j/2
        shapes={k:move(p[k],z=dz) for k in MOVING}
        # Ideal tangency at each centre distance is a gauge, not belt stretch.
        belt=b.belt_loop(lambda u,v:(v,b.WHEEL_PULLEY_Y+1,b.WHEEL_Z+u),
             b.WHEEL_C+dz,b.pitch_radius(60),b.pitch_radius(20),(0,b.BELT_WIDTH,0))
        hits=[]
        for k,h in pairs:
            v=common(shapes[k],p[h])
            if v>1e-5:hits.append([k,h,round(v,6)])
        # Check against fixed solids plus the moved motor parts.
        for k,s in {**fixed,**shapes}.items():
            if (v:=common(belt,s))>1e-5:hits.append(['22',k,round(v,6)])
        rows.append(dict(dz_mm=dz,center_mm=round(b.WHEEL_C+dz,5),
                 pitch_length_mm=round(b.belt_length(b.WHEEL_C+dz,b.pitch_radius(60),b.pitch_radius(20)),5),
                 M5_Pi=distance(shapes['28'],p['100']),M5_MAG4=distance(shapes['28'],p['A0']),
                 M5_frame=distance(shapes['28'],p['42']),motor_floor=distance(shapes['23'],p['121']),
                 collisions=hits))
        print(dz,rows[-1],flush=True)
    with (D/'travel.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:w.writerow({**r,'collisions':json.dumps(r['collisions'])})
    return dict(near_pairs=pairs,samples=rows,
        original_at_035_Pi_mm3=common(move(orig['28'],z=.35),orig['100']),
        original_at_075_MAG4_mm3=common(move(orig['28'],z=.75),p['A0']),
        original_at_4_frame_mm3=common(move(orig['28'],z=4),orig['42']),
        original_at_4_Pi_mm3=common(move(orig['28'],z=4),p['100']))
def checks(ps,src):
    p={q.id:q.shape for q in ps}
    orig={q.id:q.shape for q in src}
    invalid=[q.id for q in ps if not b.BRepCheck_Analyzer(q.shape).IsValid() or vol(q.shape)<=0]
    print('invalid',invalid,flush=True)
    hits=inspect_pair(ps)
    print('static',hits,flush=True)
    speeds=tension(ps,src)
    sweeps={}
    for a in (0,.30,.50):
        sweeps[str(a)]=[[n,q.id,round(v,6)] for n,s in envelope(allowance=a) for q in ps
                         if q.id not in {'43','98','L0','L1','T0','T1'} and (v:=common(s,q.shape))>1e-5]
    # This checks an actual fixed volume, NOT a thermal prediction.
    fan=cyl((-.5,49,268.9),b.Y,10.6,6)
    duct=[box(-12.5,56,221,16,16.5,59),box(-12.5,56,221,16,35,17)]
    data=dict(parts=len(ps),invalid=invalid,overlap_threshold_mm3=1e-5,static_hits_mm3=hits,
             tire_profile=WHEEL_FIT.profile().summary(),
             travel=speeds,drawer_135mm_hits=sweeps,
             fan_projection_open_fraction=1-common(fan,p['25'])/vol(fan),
             duct_hits=[(j,k,v) for j,z in enumerate(duct) for k,s in p.items() if (v:=common(s,z))>1e-5],
             original_floor_plug_mm3=common(orig['121'],p['C0']),
             distances_mm={a+' / '+c:distance(p[a],p[c]) for a,c in
             [('C0','121'),('C1','98'),('C1','T1'),('C3','121'),('C5','42'),('A1','P1'),('A61','25'),('P1','A0'),('43','28'),('A0','28'),('E1','122'),('A73','42')]},
             upper_insertion_z_mm=[358,392],
             upper_access_hits=[q.id for q in ps if q.id!='123' and
                 common(q.shape,box(-85,-58,358,255,116,34))>1e-5],
             source_sha256={s.name:hashlib.sha256(s.read_bytes()).hexdigest() for s in (R1,MAG,BOM)})
    # Negative control against actual old rear bay. This position is centred in
    # the original 36x76x57 allocation, on the old shelf at Z=245.
    rear=box(-85,-31.5,245,32,63,58)
    data['rear_trial_hits_mm3']={k:round(v,3) for k,s in orig.items()
        if k!='107' and (v:=common(rear,s))>1e-5}
    data['blocked_usb_lower_mm3']=common(box(45.5,30,249.5,20,16,13),p['98'])
    print('checks', {k:v for k,v in data.items() if k!='travel'},flush=True)
    save('clearance.json',data)
    return data
if __name__=='__main__':
    src=source()
    checks(prepare(src),src)
