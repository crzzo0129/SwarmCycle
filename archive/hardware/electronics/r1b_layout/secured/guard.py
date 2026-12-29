"""Battery gate for ring15. Vehicle coordinates in mm. M3 thread surfaces simplified."""
from math import cos, pi, sin, sqrt
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from archive.hardware.r1b_fit import core as c

b = c.b
FRAME = "MF-022 / 15 mm integral rim"
GATE = "Battery front gate"
SIDES = (-57,57)
LEVELS = (225,262)
KEEPER = 243.5


def _round(g, select):
    op = BRepFilletAPI_MakeFillet(g)
    edges = TopExp_Explorer(g, TopAbs_EDGE)
    while edges.More():
        edge = TopoDS.Edge(edges.Current())
        rad = select(*[round(v, 4) for v in c.bb(edge)])
        if rad:
            op.Add(rad, edge)
        edges.Next()
    return op.Shape()


def _rect(x,y,z,w,h,t,r):
    solid = c.box(x,y,z,w,h,t)
    return _round(solid, lambda a,i,j,b,k,l: r if b-a>.1 else None)


def _cone(x,y,z,r0,r1):
    return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x,y,z),gp_Dir(1,0,0)), r0,r1,r1-r0).Shape()


def _head_clearance(y,z,face):
    return _cone(face-1.5,y,z,1.7,3.4)


def _bolt(y,z,face,length):
    # ISO-style 90 degree flat-head screw. Recess 0.2 below the adjacent face.
    tip = face-.2
    screw = c.fuse(c.cyl((tip-length,y,z),b.X,1.5,length-1.5),
                   _cone(tip-1.5,y,z,1.5,3.0))
    r = 2/sqrt(3)
    key = b.prism([(tip-1.0,y+r*cos(a*pi/3),z+r*sin(a*pi/3)) for a in range(6)],
                  (1.2,0,0))
    return c.cut(screw,key)


def gate():
    g = c.cut(c.box(90,-62,216,3,124,53), c.box(89,-46,233,5,14,40))
    g = _round(g,lambda a,i,j,b,k,l: (4 if abs(i)==62 else 2.5) if b-a>2.9 else None)
    # Clear bands and tray. Only three lands meet rigid segments of the tray nose.
    g = c.cut(g,c.box(89,-50,214,1.75,100,58))
    g = _round(g,lambda a,i,j,b,k,l: .5 if (a==b and a in (90.75,93)
                and -47<i<-31 and j<250) else None)
    for start,width in [(-41,10),(-14,28),(31,10)]:
        g = c.fuse(g,_rect(90.4,start,219,.45,width,4,1.2))
    for y in SIDES:
        for z in LEVELS:
            g = c.cut(g,c.cyl((89,y,z),b.X,1.7,5),_head_clearance(y,z,93))
    return g


def design(items):
    """Return fixed and removable solids, plus host-specific subtractive tools."""
    assert FRAME in items
    add = {GATE:gate()}
    cuts = []
    for y in SIDES:
        # Keyed strip remains attached to the host when the lid is removed.
        strip = _rect(84.5,y-4,220,3,8,47,1.5)
        cuts.append(_rect(86.8,y-4.2,219.8,.7,8.4,47.4,1.7))
        for z in (*LEVELS,KEEPER):
            strip = c.cut(strip,c.cyl((84,y,z),b.X,1.5,4))
            cuts.append(c.cyl((86,y,z),b.X,1.7,5))
            if z==KEEPER:
                cuts.append(_head_clearance(y,z,90))
                add[f"Battery keeper M3x5 {y:+d}"] = _bolt(y,z,90,5)
            else:
                add[f"Battery gate M3x8 {y:+d} {z:d}"] = _bolt(y,z,93,8)
        add[f"Battery tapped strip {y:+d}"] = strip
    return add,{FRAME:cuts}

def add_rear_stops(installed):
    """Fill the last 1.25 mm of both fork rail channels, retaining their clear width."""
    out = {}
    for name,y in [('L02',-49),('R02',44.2)]:
        # The extra 0.1 above and below lies in the existing lips, for robust fusion.
        rib = c.box(50,y,219.2,1.25,4.8,3.6)
        out[name] = c.fuse(installed[name],rib)
    return out


def removable(name):
    """Only these parts are detached to replace the battery."""
    return name == GATE or name.startswith("Battery gate M3x8 ")


def verify_guard(installed):
    """Check the merged assembly. Supply the final, vehicle-coordinate STEP leaves."""
    import json
    import sys
    from ..measured import build as mb
    from ..layout import clashes, SNAP

    # The local electronics STEP omits the projecting front magnetic head.
    sys.path.insert(0,str(SNAP))
    try:
        import whole_check as wc
    finally:
        sys.path.pop(0)
    extra = {}
    for i,row in enumerate(json.loads((SNAP/'whole.json').read_text('utf8'))):
        code = row['part']
        if code not in ('MF-055A','MF-055B','M4-FL','P34-A','P34-B','P34-C','M3-10','M4-10','MF-014'):
            continue
        for j,g in enumerate(wc.load(str(SNAP/'step'/(code+'.step')))):
            g = wc.transformed(g,wc.placement(row).ravel().tolist())
            if c.broad(c.bb(g),[85,-65,170,157,65,284]):
                extra[f'{code} ref {i}.{j}'] = g
    front, = [s for k,s in extra.items() if k.startswith('MF-055A')]
    gate_shape = installed[GATE]
    tray = installed['M7 / thin slide trial']
    removable_parts = {k:g for k,g in installed.items() if removable(k)}
    assert len(removable_parts)==5
    stay = {k:g for k,g in installed.items() if not removable(k)} | extra
    moving = {'38 x 77.4 x 38.5 mm','M7 / thin slide trial','Pad','Band -28','Band +16',*mb.ROOTS}
    assert moving <= stay.keys()
    obstacles = {k:g for k,g in stay.items() if k not in moving}
    shaft = {f'{y},{z}':c.cyl((93,y,z),b.X,6,55) for y in SIDES for z in LEVELS}

    # Conservatively enclose the rounded U-slot. Withdraw 10 mm then drop 40 mm
    # to pass the leads without pulling a plug through a closed opening.
    strips = [(-62,-46,269),(-46,-43.5,235.5),(-43.5,-34.5,233),
              (-34.5,-32,235.5),(-32,62,269)]
    cover = [c.box(89,y,216,5,v-y,u-216) for y,v,u in strips]
    left = abs(c.vol(c.cut(gate_shape,*cover)))
    assert left < 1e-5
    pull = {f'pull {i}':c.box(90,y,216,13,v-y,u-216) for i,(y,v,u) in enumerate(strips)}
    drop = {f'drop {i}':c.box(100,y,176,3,v-y,u-176) for i,(y,v,u) in enumerate(strips)}
    # Optional straight continuation of the lead gauges, not a plug model.
    roots = {k+' extension':c.cyl((90,mb.LEFT-r,z),b.X,a,20)
             for k,(_,z,r,a) in mb.ROOTS.items()}
    # Include backward travel to the hard stops in addition to the forward stroke.
    all_boxes = mb.sweep(mb.slabs(mb.moving_parts()),.4)
    stroke = {key:c.fuse(g,c.move(g,-.25)) for key,g in all_boxes.items()}
    rear = {name:dict(gap_mm=c.distance(tray,installed[name]),
                      overlap_mm3=[c.common(c.move(tray,-.35,dy,dz),installed[name])
                                   for dy in (-.4,.4) for dz in (-.4,.4)])
            for name in ('L02','R02')}
    assert all(abs(v['gap_mm']-.25)<1e-4 and min(v['overlap_mm3'])>.5
               for v in rear.values()),rear
    tests = dict(nearby=clashes(removable_parts,extra),driver=clashes(shaft,stay),
                 removal=clashes(pull|drop,stay|roots),
                 tray=clashes(stroke,obstacles))
    # Intentional overlap of the rigid tray nose with the fixed stops at +0.50.
    stop = [c.common(gate_shape,c.move(tray,.5,dy,dz))
            for dy in (-.4,.4) for dz in (-.4,.4)]
    assert min(stop)>1 and not any(tests.values()), tests
    return dict(tests_mm3=tests,rear_stops=rear,cover_residual_mm3=left,
                tray_stop_gap_mm=c.distance(gate_shape,tray),
                tray_overlap_at_half_mm_mm3=stop,
                pack_gap_mm=c.distance(gate_shape,stay['38 x 77.4 x 38.5 mm']),
                web_gap_mm=min(c.distance(gate_shape,stay[k]) for k in ('Band -28','Band +16')),
                lead_20mm_extension_gap_mm=min(c.distance(gate_shape,p) for p in roots.values()),
                front_link_gap_mm=c.distance(front,gate_shape))
