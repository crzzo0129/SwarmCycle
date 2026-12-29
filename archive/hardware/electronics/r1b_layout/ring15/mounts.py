"""Audit the released geometry, not the nominal part list. Coordinates in mm."""
from pathlib import Path
import csv
import hashlib
import json
import sys
from archive.hardware.r1b_fit import core as c
from archive.hardware.electronics.r1b_layout.layout import SNAP, SNAP_INDEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
def faces(g):
    it=TopExp_Explorer(g,TopAbs_FACE)
    while it.More():
        yield TopoDS.Face(it.Current())
        it.Next()
def cylinders(g,inner=True):
    result=set()
    for f in faces(g):
        sf=BRepAdaptor_Surface(f)
        if sf.GetType()!=GeomAbs_Cylinder:continue
        if inner and f.Orientation()!=TopAbs_REVERSED: continue
        cf=sf.Cylinder()
        direction=cf.Axis().Direction().Coord()
        axis=max(range(3),key=lambda j:abs(direction[j]))
        if abs(direction[axis])<.99999:continue
        uv=[j for j in range(3) if j!=axis]
        origin=cf.Location().Coord()
        limits=c.bb(f)
        result.add(('XYZ'[axis],*(round(x,4) for x in (origin[uv[0]],origin[uv[1]],2*cf.Radius(),limits[axis],limits[3+axis]))))
    return sorted(result)

b=c.b
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[4]
EPS=1e-5
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def audit():
    meta=json.loads((HERE/'roundtrip.json').read_text('utf8'))
    fit=json.loads((HERE/'fit.json').read_text('utf8'))
    step=HERE/meta['file']
    assert digest(step)==meta['sha256']
    assert digest(HERE/'MF-022-15.step')==fit['MF022_roundtrip']['sha256']
    items=dict(c.leaves(step))
    assert len(items)==meta['parts']==224

    def part(prefix):
        s,=[g for k,g in items.items() if k.startswith(prefix)]
        return s

    def bores(g,axis,d):
        # Arc surfaces alone do not establish a through-hole. Confirm by probes below.
        return [row for row in cylinders(g) if row[0]==axis and row[3]==d]

    def centres(g,axis,d):
        return {(row[1],row[2]) for row in bores(g,axis,d)}

    def hits(g):
        return {k:round(v,6) for k,other in items.items() if (v:=c.common(g,other))>EPS}

    def frac(g,host):
        return round(c.common(g,host)/c.vol(g),5)

    ring=part('MF-022')
    plate=items['MF-047']
    corners=sorted(centres(ring,'Z',4.4))
    assert set(corners)==centres(plate,'Z',4.5) and len(corners)==4
    assert len(centres(ring,'Z',4.2))==4
    assert centres(ring,'Z',4.2)==centres(plate,'Z',5.5)
    cover=[]
    for i,(x,y) in enumerate(corners,1):
        stud=items[f'M4x32 bolt {i}']
        nut=items[f'M4 nut {i}']
        p=c.cyl((x,y,300),b.Z,2,27)
        assert (x,y) in centres(nut,'Z',4)
        assert frac(p,stud)==1 and c.common(stud,ring)+c.common(stud,plate)<EPS
        assert c.distance(nut,plate)==c.distance(stud,ring)==0
        cover.append(dict(xy=(x,y),stud_to_rim_bore=c.distance(p,ring),
                     stud_to_top_bore=c.distance(p,plate),
                     insertion_hits=hits(c.cyl((x,y,264),b.Z,3.5,32))))
    inner=[]
    for x,y in sorted(centres(ring,'Z',4.2)):
        fork=items['R02' if y>0 else 'L02']
        assert c.common(c.cyl((x,y,300),b.Z,2,27),fork)<EPS
        inner.append(dict(xy=(x,y),gap_z=15,
                     axis_to_fork_mm=round(c.distance(c.cyl((x,y,302),b.Z,.001,6),fork)+.001,3)))
    print('Top',cover,flush=True)

    pi=items['Pi 5 PCB']
    pcb=part('B0 /')
    def B(i):
        return part(f'B{i} /')
    stack=[]
    clamps=[]
    assert centres(pi,'Y',2.7)==centres(pcb,'Y',2.7)
    for i in range(4):
        n=40+4*i
        x,z=((-39,19)[i%2],(250.5,299.5)[i//2])
        bracket=B(56+i%2)
        segments=[pi,B(n),pcb,B(n+1),bracket]
        probe=c.cyl((x,26,z),b.Y,1.25,24)
        assert all((x,z) in centres(g,'Y',2.7) and c.common(g,probe)<EPS for g in segments)
        assert all(c.distance(g,h)==0 for g,h in zip(segments,segments[1:]))
        assert all(c.common(probe,g)>EPS for g in [B(n+2),B(n+3)])
        stack.append(dict(xz=(x,z),pcb_clearance=c.distance(probe,pcb)))
        j=58+3*i
        x,z=((-31.5,19)[i%2],(260.35,281.35)[i//2])
        shank=c.cyl((x,49,z),b.Y,1,6)
        fork=items['R02']
        assert frac(shank,B(j))==1 and (x,z) in centres(bracket,'Y',2.2)
        assert c.common(shank,fork)<EPS and c.distance(fork,bracket)==0
        assert c.distance(fork,B(j+1))==0 and c.distance(B(j+1),B(j+2))==0
        clamps.append(dict(xz=(x,z),radial_gap=c.distance(shank,fork),
                           washer_to_rim=c.distance(B(j+1),ring),
                           nut_to_rim=c.distance(B(j+2),ring),
                           straight_tool_overlap_mm3=round(c.common(c.cyl((x,55.5,z),b.Y,2.5,30),ring),5)))
    assert not cylinders(items['Active Cooler'])
    print('Pi and R02',clamps,flush=True)

    # 0.05 mm slices at the back faces of supports. No strength inference.
    backing={}
    def seat(k,host,box):
        g=items[k]
        assert not cylinders(g) and c.distance(g,host)==0
        probe=c.box(*box)
        backing[k]=dict(flat_area=round(c.vol(probe)/.05,3),
                        backed_area=round(c.common(probe,host)/.05,3),
                        bounds=[round(v,3) for v in c.bb(g)])
    for x in (16,80):
        seat(f'PDB support {x}',ring,(x-3,-73.55,232,6,.05,50))
    for z in (239.25,275.25):
        seat(f'PD rail {z}',ring,(-87.25,-49,z,.05,53,4))
    for x in (-24,18):
        seat(f'CAN saddle {x}',items['L02'],(x,-49.05,275,5,.05,24))
    seat('IMU shoe',ring,(46.5,-11,302,12,22,.05))
    blanks=['PD / PCB','PD / base','CANable / board allowance','IMU reserve','M2E:66.0']
    assert all(not cylinders(items[k]) for k in blanks)
    assert c.distance(items['CANable / plug allowance'],items['CAN saddle -24'])==1
    pdb=items['mjpower-ss r2']
    board_holes=bores(pdb,'Y',2.5)
    assert len(board_holes)==4
    points=[]
    for _,x,z,diam,a,end in board_holes:
        rail=items[f'PDB support {x:g}']
        assert c.common(c.cyl((x,a,z),b.Y,diam/2,end-a),pdb)<EPS
        assert c.distance(rail,pdb)==0
        backing_probe=c.cyl((x,-73.55,z),b.Y,2.5,.05)
        rail_probe=c.cyl((x,-73.5,z),b.Y,1.25,2)
        wall_probe=c.cyl((x,-77,z),b.Y,1.25,3.5)
        assert frac(rail_probe,rail)==1 and (x,z) not in centres(ring,'Y',2.5)
        points.append(dict(xz=(x,z),diameter=diam,range_y=[a,end],
                     support_filled=frac(rail_probe,rail),
                     wall_filled=frac(wall_probe,ring),disc_backed=frac(backing_probe,ring),
                     approach_5x25=hits(c.cyl((x,end,z),b.Y,2.5,25))))
    print('Power board',points,flush=True)
    assert len(bores(ring,'X',4.3))==len(bores(ring,'Y',4.3))==8
    assert len(bores(items['R01'],'Y',4.4))==4
    assert len(bores(items['D37:18.0'],'Y',4.5))==4
    tray=part('M7 / thin')
    assert not cylinders(tray)
    bands=[c.bb(items[k]) for k in ('Band -28','Band +16')]

    # Only the selected rear components absent from the local export need the baseline.
    snap=SNAP
    sys.path.insert(0,str(snap))
    import whole_check as wc
    assert digest(snap/'whole.json')==fit['inputs']['placements']
    assert digest(SNAP_INDEX)==fit['inputs']['index']
    rows=json.loads((snap/'whole.json').read_text('utf8'))
    assert len(rows)==209
    saved={name:digest(snap/'step'/(name+'.step')) for name in dict.fromkeys(r['part'] for r in rows)}
    assert hashlib.sha256(json.dumps(saved,sort_keys=True).encode()).hexdigest()==fit['inputs']['step_set']
    assert sum(r['part']=='M4-FL' for r in rows)==16
    def snapshot(name):
        row,=[r for r in rows if r['part']==name]
        shape,=wc.load(str(snap/'step'/(name+'.step')))
        return wc.transformed(shape,wc.placement(row).ravel().tolist())
    rear={k:cylinders(snapshot(k)) for k in ('M2A','M2C','M2D','MF-034')}
    ref,=(ROOT/'archive/outputs/SwarmCycle_R1B').glob('M2A_MKS_*/04_*.csv')
    with ref.open(encoding='utf-8-sig') as f:
        # Looking at the component face from the rear, +U points toward -Y.
        mks=[(-float(r['中心U']),200+float(r['中心V']),float(r['直径']))
             for r in csv.DictReader(f) if r['类别']=='PCB']
    assert len(mks)==6
    gaps=[]
    for y,z,d in mks:
        g=c.cyl((-98.25,y,z),b.X,d/2,1.6)
        assert frac(g,items['M2E:66.0'])==1
        assert not any(ax=='X' and u==y and v==z for ax,u,v,*_ in rear['M2D'])
        gaps.append(dict(yz=[y,z],drawing_d=d,m2e_filled=1,m2d_matching_hole=False))

    result=dict(step=step.name,sha256=meta['sha256'],step_leaves=len(items),
                thresholds_mm3=EPS,units='mm',corner_top=cover,inner_top=inner,
                board_stack=stack,clamps=clamps,solid_supports=backing,solid_gauges=blanks,
                pdb=points,tray_bands=bands,ring_bores=[r for r in cylinders(ring) if r[3]<9],
                rear_snapshot_cylinders=rear,mks=gaps,mks_reference_sha256=digest(ref))
    (HERE/'mounts.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    print('Verified',len(items),'STEP entries and mounting interfaces. Missing seats documented.')


if __name__=='__main__':
    audit()
