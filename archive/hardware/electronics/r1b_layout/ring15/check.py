"""R1B raised frame, unchanged flat lid, no standoffs. Accepted layout, for fit checks. All lengths are in mm."""
from pathlib import Path
import json
from archive.hardware.electronics.r1b_layout.measured import build as mb,deliver as prev
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.dock_wiring.geometry import report
ib,b,c,m=mb.ib,mb.b,mb.c,mb.m
HERE=Path(__file__).resolve().parent
CACHE=m.ROOT/'tmp/electronics_fit/ring15_viewer_mesh.json'

from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE,TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Vec
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepCheck import BRepCheck_Analyzer
def items(shape,kind=TopAbs_FACE):
    i=TopExp_Explorer(shape,kind)
    while i.More():
        yield i.Current()
        i.Next()
def upperfaces(g):
    return [TopoDS.Face(i) for i in items(g) if c.bb(i)[2]>307.99999]
def clean(g):
    op=ShapeUpgrade_UnifySameDomain(g,True,True,True)
    op.Build()
    return op.Shape()

def rounded(u,v,r,d):
    return c.fuse(c.box(-u,-v+r,308,2*u,2*(v-r),d),
                  c.box(-u+r,-v,308,2*(u-r),2*v,d),
                  *[c.cyl((x,y,308),b.Z,r,d) for x in (r-u,u-r) for y in (r-v,v-r)])
def rim(centres):
    # Match MF-047 R12. Internal R9 maintains 3 mm radial thickness.
    wall=c.cut(rounded(90,77,12,15),rounded(87,74,9,15))
    for x,y in centres:
        wall=c.fuse(wall,c.cyl((x,y,308),b.Z,5.25,15))
        wall=c.cut(wall,c.cyl((x,y,307),b.Z,2.2,17))
    return clean(wall)
def valid(s):
    return len(list(items(s,TopAbs_SOLID)))==1 and BRepCheck_Analyzer(s).IsValid()


def xy(g):
    bb=c.bb(g)
    return tuple(round((bb[i]+bb[i+3])/2,3) for i in range(2))


def hardware(plate,bolts,nuts,lift):
    out={'MF-047':c.move(plate,z=lift)}
    length=32
    for i,(x,y) in enumerate(sorted(map(xy,bolts.values())),1):
        nut,=[g for g in nuts.values() if xy(g)==(x,y)]
        out[f'M4 nut {i}']=c.move(nut,z=312+lift-315.8)
        out[f'M4x{length} bolt {i}']=c.fuse(c.cyl((x,y,300),b.Z,2,length),
                                               c.cyl((x,y,296),b.Z,3.5,4))
    return out


def analyse(base,plate,hashes):
    original,pi,rev,labels,wires,dev,mounts,leads=base
    measured=json.loads((mb.HERE/'checks.json').read_text('utf8'))
    assert measured['inputs']==hashes and not any(measured['checks_mm3'].values())
    parts=mb.moving_parts()
    _,radii,r=ib.routes()['DD9015 feed']
    leads=leads|{'DD9015 feed':ib.rounded(measured['DD_points_mm'],radii).solid(r)}
    bolts={k:g for k,g in original.items() if k.startswith('E12:') and c.bb(g)[5]>308}
    nuts={k:g for k,g in original.items() if k.startswith('E14:') and c.bb(g)[5]>308}
    assert len(bolts)==len(nuts)==4
    fixed={k:g for k,g in original.items() if k not in bolts|nuts and not k.startswith(('MF-048:','MF-049:'))}
    mounts={k:g for k,g in mounts.items() if k not in ('MF-047 windows','Cable hood')}
    for k,g in [('MF-040','Body'),('MF-023','Tray')]:
        key,=[n for n in fixed if n.startswith(k+':')]
        fixed[key]=parts[g]
    env=fixed|pi|rev|wires|dev|mounts|leads|{k:g for k,g in parts.items() if k not in ['Body','Tray']}
    ring=ib.p.one(fixed,'MF-022')
    code,=[k for k in fixed if k.startswith('MF-022:')]
    others={k:v for k,v in env.items() if k!=code}
    centres=sorted(map(xy,bolts.values()))
    surface,=upperfaces(ring)
    full=BRepPrimAPI_MakePrism(surface,gp_Vec(0,0,15)).Shape()
    extension=rim(centres)
    raised=clean(c.fuse(ring,extension))
    assert valid(raised) and valid(extension)
    fixed[code]=raised
    top=hardware(plate,bolts,nuts,15)
    deck=top['MF-047']
    changed={'MF-022 extension':extension,**top}
    clash=m.clashes({'full extrusion':full},others|top)
    print('Raising the full face',clash,flush=True)
    tests={'new_pairs':m.clashes(changed),
           'fit_new_parts':m.clashes(changed,others),
           'drawer_135':m.clashes(mb.sweep(mb.slabs(parts),.4),{'MF-022':raised,**top}),
           'fasteners_and_lid':m.clashes(top,{'MF-022':raised})}
    assert not any(tests.values()),tests
    assert abs(c.vol(raised)-c.vol(ring)-c.vol(extension))<m.EPS
    holes=[c.common(c.cyl((x,y,300),b.Z,2.2,23),raised) for x,y in centres]
    assert max(holes)<m.EPS and c.distance(raised,deck)<1e-5
    on_plate=c.common(extension,c.move(deck,z=-.1))/.1
    gaps={'Pi_cable_to_plate':c.distance(leads['Pi power'],deck),
          'Pi_elbow_to_plate':c.distance(dev['Pi USB-C'],deck),
          'Pi_cable_to_frame':c.distance(leads['Pi power'],raised),
          'Pi_cable_to_new_wall':c.distance(leads['Pi power'],extension)}
    results=dict(inputs=hashes,base_mm=c.bb(plate),deck_mm=c.bb(deck),frame_mm=c.bb(raised),
         threshold_mm3=m.EPS,modelled_neighbours=len(others),mounting_centres_mm=centres,
         full_face_intersection_mm3=clash,added_volume_mm3=c.vol(extension),
         full_extrusion_volume_mm3=c.vol(full),wall_thickness_mm=3,boss_OD_mm=10.5,
         through_hole_D_mm=4.4,through_hole_intrusion_mm3=holes,seat_mm2=on_plate,
         gaps_mm=gaps,interference_mm3=tests)
    print('Integrated frame',tests,gaps,flush=True)
    # Inserting upward, the head needs a straight approach from underneath.
    swept={str(x)+','+str(y):c.cyl((x,y,264),b.Z,3.5,36) for x,y in map(xy,bolts.values())}
    results['head_approach_if_boards_installed_mm3']=m.clashes(swept,env)
    results['head_approach_before_PDB_mm3']=m.clashes(swept,{k:g for k,g in env.items()
                                        if not k.startswith(('mjpower-ss','PDB support'))})
    assert not results['head_approach_before_PDB_mm3']
    print('Fit bolts before PDB',results['head_approach_if_boards_installed_mm3'],flush=True)
    part=HERE/'MF-022-15.step'
    b.write_step(part,'MF-022 / 15 mm integral rim',raised)
    check=b.read_step(part)
    assert valid(check) and abs(c.vol(check)-c.vol(raised))<.01
    results['MF022_roundtrip']=dict(volume_change_mm3=c.vol(check)-c.vol(raised),
                                    one_valid_solid=True,sha256=m.digest(part))
    report(HERE/'fit.json',results)
    return (fixed,pi,rev,labels,wires,dev,mounts,leads),parts,top


def write(data,parts,top):
    rows=[]
    for key,name,g,col in prev.records(data,parts):
        if key=='space':continue
        if name.startswith('MF-022'):
            key,name,col='rim','MF-022 / 15 mm integral rim','477D91'
        rows.append((key,name,g,col))
    assert sum(row[0]=='rim' for row in rows)==1
    for k,g in top.items():
        key='tray' if k=='MF-047' else 'support'
        color='86ACBC' if key=='tray' else 'AD7729'
        rows.append((key,k,g,color))
    groups={**prev.TITLES,'tray':'05 · MF-047 原平板抬高 15 mm','support':'19 · 四角紧固件占位','rim':'20 · 一体加高环框'}
    grouped={k:[] for k in groups.values()}
    for key,name,s,rgb in rows:
        export.COL[rgb]=rgb
        if not s.Location().IsIdentity():
            s=b.BRepBuilderAPI_Transform(s.Located(b.TopLoc_Location()),
                                        s.Location().Transformation(),True).Shape()
        grouped[groups[key]].append((name,s,rgb))
    step=HERE/'R1B-ring-15.step'
    result=export.write(step,grouped)
    report(HERE/'roundtrip.json',dict(**result,sha256=m.digest(step)))
    print('Reimport',result,flush=True)
    model=[dict(g=k,n=n,c='#'+color,**b.mesh(shape)) for k,n,shape,color in rows]
    for key,shape in data[0].items():
        if key.startswith('D23:'):
            model.append(dict(g='drive',n=key,c='#718296',**b.mesh(shape)))
    CACHE.write_text(json.dumps(model,ensure_ascii=False,separators=(',',':')),encoding='utf8')


def viewer():
    lib=m.ROOT/'hardware/scripts/viewer_lib'
    tpl=(HERE/'view.in.html').read_text('utf8')
    js=(lib/'three.min.js').read_text('utf8')
    license=(lib/'three-LICENSE.txt').read_text('utf8')
    page=tpl.replace('<!--LIB-->','<script>/*'+license+'*/\n'+js+'\n</script>')
    (HERE/'index.html').write_text(page.replace('/*MODEL*/',CACHE.read_text('utf8')),encoding='utf8')


if __name__=='__main__':
    raw,old,power,hashes=m.load_context()
    pi,rev,labels,ow,_=m.lower()
    data,_,_=ib.components(raw,old,power,pi,rev,labels,ow)
    write(*analyse(data,old['MF-047'],hashes))
    viewer()
