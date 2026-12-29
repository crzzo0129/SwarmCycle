"""Single through fastener at each Pi/Rev B hole. All lengths are millimetres."""
from .reference import c, clean, valid, layout, AXES, DROP, cylinder, hexagon, RIM

b=c.b

def rail(top):
    # Identical reversible edge rails. The side slots open toward the board centre.
    # The cross-beam passes outside the GPIO connector and the USB-C keepout.
    z = 299.5 if top else 250.5
    def block(x,y,t,w,h,d):
        return c.box(x,y,z+t if top else z-t-d,w,h,d)
    bar=block(-41.75,39.5,3.8,63.5,5.0,2.6)
    for x in (-39,19):
        tip=block(x-2.75,28.8,-2.15,5.5,16,6.45)
        slot=c.fuse(block(x-1.5,28,-3.2,3,18,3.2),cylinder((x,z),28,46,1.5))
        bar=c.fuse(bar,c.cut(tip,slot))
    return clean(bar)


def build(items):
    remove={'R02'} | {k for k in items if DROP.match(k)}
    assert len(remove)==31
    add={'Edge rail lower':rail(False),'Edge rail upper':rail(True)}
    fork=items['R02']
    for x in (-31.5,19):
        for z in (260.35,281.35):
            fork=c.fuse(fork,cylinder((x,z),49,55,1.26))
    for i,axis in enumerate(AXES,1):
        # Integrally moulded seating faces bear on the MAG4 mounting lands.
        fork=c.fuse(fork,cylinder(axis,45.8,49.2,2.65))
        fork=c.cut(fork,cylinder(axis,45.6,55.1,1.45),cylinder(axis,52.2,55.1,2.6))
        stem=f'P{i} / '
        bolt=c.fuse(cylinder(axis,22.2,52.2,1.25),cylinder(axis,52.2,54.7,2.25))
        add[stem+'bolt M2.5x30']=c.cut(bolt,hexagon(axis,53.6,1.2,2))
        add[stem+'nut M2.5']=c.cut(hexagon(axis,25,2,5),cylinder(axis,24.9,27.1,1.25))
    add['R02']=clean(fork)
    kept={k:g for k,g in items.items() if k not in remove}
    assert all(valid(g) for g in add.values())
    board=next(g for k,g in kept.items() if k.startswith('B0 /'))
    pi=kept['Pi 5 PCB']
    cooler=kept['Active Cooler']
    clashes=layout.clashes(add)+layout.clashes(add,kept)
    if clashes: raise ValueError(clashes)
    sub={k:v for k,v in kept.items() if k in ('Pi 5 PCB','Active Cooler','GPIO','USB and RJ45','Pi edge ports') or k.startswith('B') and ' / ' in k and k[1].isdigit()}
    sub.update(add)
    report=[]
    for i,axis in enumerate(AXES,1):
        stem=f'P{i} / '
        rail_part=add['Edge rail lower' if i<3 else 'Edge rail upper']
        screw=add[stem+'bolt M2.5x30']
        nut=add[stem+'nut M2.5']
        # Model tool envelopes while the right fork is still outside the main frame.
        avoid={k:g for k,g in sub.items() if not k.startswith(stem)}
        tube=c.cyl((axis[0],-7,axis[1]),b.Y,3.8,33.95)
        driver=cylinder(axis,54.71,90,2.3)
        tools=layout.clashes({'driver':driver,'nut driver':tube},avoid)
        assert not tools,tools
        chain=[screw,add['R02'],board,rail_part,pi,nut,screw]
        assert all(c.distance(a,v)<1e-5 for a,v in zip(chain,chain[1:]))
        assert abs(c.common(cylinder(axis,51.7,52.2,2.25),add['R02'])-
                   0.5*3.141592654*(2.25**2-1.45**2))<1e-3
        report.append(dict(xz=axis,drive_and_nut_access_before_install=tools,
                           tip_to_R01=c.distance(screw,kept['R01']),
                           head_to_frame=c.distance(screw,kept[RIM]),
                           rail_to_cooler=c.distance(rail_part,cooler),
                           radial_clearance=min(c.distance(screw,pi),c.distance(screw,board))))
    return remove,add,dict(axes=report,pcb_gap=c.distance(pi,board),conflicts=clashes,
                           identical_rails_mm3=[c.vol(add[k]) for k in ('Edge rail lower','Edge rail upper')])
