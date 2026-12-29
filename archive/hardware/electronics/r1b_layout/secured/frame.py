"""Frame retention, magnetic flange sockets and insulated mjpower carrier.
Threads are represented on their nominal envelopes, not drill diameters.
"""
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.gp import gp_Ax2,gp_Dir,gp_Pnt
from archive.hardware.r1b_fit import core as c
from ..ring15.check import clean

b=c.b
AXES=((16,235),(16,279),(80,235),(80,279))
TABS=((9,244),(9,269),(65,228),(65,286))
FORK=[(x,y) for x in (-52.5,52.5) for y in (-52,52)]
RING='MF-022 / 15 mm integral rim'


def flange_ports():
    for i,axis in enumerate((b.X,b.Y)):
        for sign in (-1,1):
            for u in (-14.5,14.5):
                for z in (289,301):
                    base=(90*sign,u,z) if i==0 else (u,77*sign,z)
                    yield base,tuple(-sign*v for v in axis)


def cone(p,axis,r0,r1,h):
    return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(*p),gp_Dir(*axis)),r0,r1,h).Shape()


def design(items):
    new={}
    cuts={RING:[], 'R02':[], 'L02':[], 'PDB support 16':None,'PDB support 80':None,
          'LB1 alternate profile':None}
    # Keep the original washer. Use a low-profile head instead of a cut-down screw.
    new['Roller LB1 M4x16 low head']=c.fuse(c.cyl((18,-58,257.95),b.Y,4,2),
                                            c.cyl((18,-56,257.95),b.Y,2,16))
    for i,(base,d) in enumerate(flange_ports(),1):
        cuts[RING].append(c.cyl(base,d,3.0,5.15))
        new[f'Dock M4 threaded bush {i:02}']=b.ring(base,d,3,2,5)
    # Reach the fork plate in the notch, not the unoccupied inner hole at Y=40.
    for i,(x,y) in enumerate(FORK,1):
        cuts[RING].append(c.cyl((x,y,301.9),b.Z,1.7,6.2))
        cuts['L02' if y<0 else 'R02'].append(c.cyl((x,y,295.4),b.Z,2.1,6.7))
        new[f'Fork M3 threaded bush {i}']=b.ring((x,y,295.8),b.Z,2.1,1.5,6.2)
        new[f'Fork M3x12 {i}']=c.fuse(c.cyl((x,y,296),b.Z,1.5,12),
                                      c.cyl((x,y,308),b.Z,2.75,3))
    # Open-backed metal carrier, insulating facing strips at the PCB edges.
    # The four wall fasteners use independent lugs on solid stock.
    plate=c.cut(c.box(13,-73.5,232,70,1.8,50),c.box(19,-74,235,58,3,44))
    plate=c.fuse(plate,*[c.box(6,-73.5,z-3,9,1.8,6) for z in (244,269)],
                 *[c.box(62,-73.5,z,6,1.8,9) for z in (225,280)])
    for i,(x,z) in enumerate(TABS,1):
        # Flat-head screws, Ø4 x 90°, 0.1 mm below flush with outside of shell.
        point=(x,-77,z)
        cuts[RING].extend([cone(point,b.Y,2.1,1.1,1),c.cyl(point,b.Y,1.1,4)])
        plate=c.cut(plate,c.cyl((x,-74,z),b.Y,1,3))
        new[f'PDB carrier M2x5 CSK {i}']=c.fuse(cone((x,-76.9,z),b.Y,2,1,1),
                                                c.cyl((x,-75.9,z),b.Y,1,4))
    for i,(x,z) in enumerate(AXES,1):
        plate=c.cut(plate,c.cyl((x,-74,z),b.Y,1,3))
        new[f'PDB insulating washer {i}']=b.ring((x,-69.9,z),b.Y,2.2,1.1,.5)
        new[f'PDB board M2x4 {i}']=c.fuse(c.cyl((x,-73.4,z),b.Y,1,4),
                                          c.cyl((x,-69.4,z),b.Y,1.9,1.5))
    # The two long edges and the cross-pieces are isolated by a single film.
    film=c.cut(c.box(13,-71.7,232,70,.2,50),c.box(19,-72,235,58,1,44))
    for x,z in AXES:
        film=c.cut(film,c.cyl((x,-72,z),b.Y,1.2,1))
    new['PDB dielectric 0.2']=clean(film)
    new['PDB tapped carrier']=clean(plate)
    return new,cuts


def index_pi(fork):
    """Restore material locally in the slotted fork, retaining four round bores."""
    for x in (-31.5,19):
        for z in (260.35,281.35):
            pad=c.box(x-4,49,z-1.6,8,6,3.2)
            fork=c.cut(c.fuse(fork,pad),c.cyl((x,48,z),b.Y,1.2,8))
    return clean(fork)
