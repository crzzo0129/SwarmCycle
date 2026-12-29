"""Independent trial for removable P34/18 holders. All dimensions are in mm."""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

from ..geometry import BASES, ROT, Z, axis_probe, b, c, cylinder, shape_ok, world
from ..routes import CHANNEL, DOWN, EXIT, TOOTH_HALF, Route, hood, point

HERE = Path(__file__).resolve().parent
SPLIT = 139.5
# Match the native seat sketch. All three values refer to the parting face.
POCKET_DIAMETER = 35.0
POCKET_OFFSET = 2.45
POCKET_DEPTH = 19.0
PLATE = 6.0
M3_AT = 16.
# The head sits 1.5 mm behind the joint on the fixed docks. Keep the
# bearing plane and thread engagement, and put the extra depth in the arm.
M4_HEAD_D = 7.
M4_HEAD_H = 4.
M4_RELIEF_D = 8.2
M4_LENGTH = {"M4-08":8., "M4-10":10., "M4-FL":12.}
FASTENER = {"front":"147","left":"129","right":"138","rear":"158"}
FLANGE_HOLES = ((-14.5,-6.),(-14.5,6.),(14.5,-6.),(14.5,6.))
BOSS = 2.2
FIT = .20
ROOT = 94.0
BREAK = {'left':74., 'right':74., 'front':84.}
R_EXIT = EXIT-SPLIT


def m4_bearing(rear):
    return SPLIT if rear else SPLIT-1.5


def arm_relief_depth(rear):
    return 4.55 if rear else 6.


def flange_bolts(side):
    """Original STEP identifiers, seat stations and transverse centres."""
    first=164 if side=="rear" else int(FASTENER[side])+4
    station=77. if side in ("left","right") else 90.
    for j,(y,z) in enumerate(FLANGE_HOLES):
        yield str(first+j),station+7.,y,z


def seat_path(side, draw=0.):
    """Let the preformed quarter bend travel with the magnet until it seats.
    A loose tail slides in the slot. The exit in the holder stays fixed.
    """
    if draw<0:
        raise ValueError("Negative insertion distance")
    rear = side=="rear"
    a,r = (18.5,6.5) if rear else (18.,R_EXIT)
    root = EXIT+draw
    lead = Route(point(side,root,17)).line(point(side,root,a))
    lead.bend(point(side,root-r,a))
    if rear:
        lead.line(point(side,138,25)).bend(point(side,138,25)+DOWN*7)
        lead.line(lead.end+2*DOWN)
    elif draw:
        lead.line(point(side,SPLIT,18+R_EXIT))
    return lead


def arm_path(side):
    """Enter through the divided face at right angles. Two tangent arcs and a line."""
    r = 12.
    a, h = SPLIT-ROOT, 18-r
    delta = math.asin((R_EXIT+r)/math.hypot(a,h)) + math.atan2(h,a)
    start = point(side,SPLIT,18+R_EXIT)
    axial = point(side,SPLIT-1,0)-point(side,SPLIT,0)
    path = Route(start).bend(point(side,SPLIT,18),math.degrees(delta),axial)
    path.line(point(side,ROOT+r*math.sin(delta),r*(1-math.cos(delta))))
    path.bend(point(side,ROOT,r),math.degrees(delta))
    return path.line(point(side,BREAK[side],0))


def frame(side, raw):
    return c.move(raw,yaw=ROT[side],rot_x=180 if side=='right' else 0,pivot=(0,0,Z))


def slab(side, s0, s1, v0=-35., v1=35., h0=-35., h1=35.):
    return frame(side,c.box(s0,v0,Z+h0,s1-s0,v1-v0,h1-h0))


def prism(side, lo, hi, profile):
    poly=b.BRepBuilderAPI_MakePolygon()
    for y,z in profile:
        poly.Add(b.gp_Pnt(lo,y,z+Z))
    poly.Close()
    face=b.BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return frame(side,b.BRepPrimAPI_MakePrism(face,b.gp_Vec(hi-lo,0,0)).Shape())


def shoulder(side,lo,hi):
    d,t=20.25,1.8
    return prism(side,lo,hi,[(-d,-d+t),(-d+t,-d),(d-t,-d),(d,-d+t),
                             (d,d-t),(d-t,d),(-d+t,d),(-d,d-t)])


def key(side, gap=0.):
    # One clipped corner prevents 180 degree assembly and wire pinching.
    w,h = 6.+gap,5.4+gap
    bevel = 2.6+gap*(2-math.sqrt(2))
    return prism(side,SPLIT-BOSS-gap,SPLIT+.15,
                 [(-w,-h),(w,-h),(w,h-bevel),(w-bevel,h),(-w,h)])


def off_axis(side, offset, s0, s1, radius):
    offset *= -1 if side=='right' else 1
    return cylinder(world(side,(s0,offset,offset)), world(side,(s1,offset,offset)),radius)


def fasteners(side, pos):
    """Bolt, insert, through clearance, insert seat. No thread detail."""
    def cyl(s0,s1,r):
        return off_axis(side,pos,s0,s1,r)
    underside = SPLIT-PLATE
    bolt = c.fuse(cyl(underside-3,underside,2.75),cyl(underside,underside+10,1.5))
    brass = c.cut(cyl(SPLIT+.1,SPLIT+5.1,2.25),cyl(SPLIT,SPLIT+5.2,1.53))
    return bolt, brass, cyl(underside-1,SPLIT+1,1.75), cyl(SPLIT-.5,SPLIT+5.65,2.25)


def make_arm(side, original):
    """Fill the old through-tool bore locally. Keep the full M6 mounting flange."""
    raw = c.cut(original,slab(side,SPLIT,200))
    plate=shoulder(side,SPLIT-PLATE,SPLIT)
    if side=='rear':
        # Clearance for the ends of BOTH ears. Do not notch through the central web.
        cuts=[c.cyl((-128,0,Z+h),b.Z,10.7,17.) for h in (-23.5,6.5)]
        notch=slab(side,125,141,12.5,30,-30,-12.5)
        plate=c.cut(plate,*cuts,notch)
        # Rebuild from the original (unpierced) tooth, not the pilot version.
        tooth=slab(side,115.8,120,-TOOTH_HALF,TOOTH_HALF,-6.5,6.5)
        arm=c.fuse(raw,tooth,plate,axis_probe(side,132.2,139.1,3.85))
    else:
        lead=arm_path(side)
        # Stop the reinforcement at the tangent. No spigot inside the M6 port.
        outer=c.fuse(*list(lead.pieces(4.05))[:-1])
        arm=c.fuse(raw,plate,axis_probe(side,ROOT,137.2,4.15),outer)
        arm=c.cut(arm,lead.solid(CHANNEL))
    bottom=SPLIT-arm_relief_depth(side=='rear')
    arm=c.cut(arm,key(side,FIT),axis_probe(side,bottom,SPLIT+.2,M4_RELIEF_D/2))
    return arm


def load_slot(side):
    """Slide the whole pre-bent lead in with the magnet. The local r direction
    joins the magnet centre to its outlet. Round the outer end of the slot."""
    rear=side=="rear"
    tangent,outer=(138.5,25.) if rear else (SPLIT,23.5)
    def at(radial,transverse):
        return ((radial+transverse)/math.sqrt(2),(transverse-radial)/math.sqrt(2))
    # Keep a lip on the vehicle side. Use two overlapping cuts to follow
    # the shoulder of the moving quarter bend without opening the back wall.
    def pocket(start,lo,hi):
        return prism(side,start,163,[at(lo,-CHANNEL),at(hi,-CHANNEL),
                                     at(hi,CHANNEL),at(lo,CHANNEL)])
    roof=cylinder(point(side,tangent,outer),point(side,163,outer),CHANNEL)
    return c.fuse(roof,pocket(tangent,outer-CHANNEL,outer),pocket(142.,15.,outer))


def make_seat(side, original):
    front=c.cut(original,slab(side,60,SPLIT))
    # Enlarge only the split holder. The donor's cup and the M4 bore stay unchanged.
    bottom = SPLIT + POCKET_OFFSET
    front = c.cut(front,axis_probe(side,bottom,bottom+POCKET_DEPTH,POCKET_DIAMETER/2))
    back=shoulder(side,SPLIT,140.4)
    seat=c.fuse(front,back,key(side))
    if side=='rear':
        seat=c.fuse(seat,hood(side))
    start=m4_bearing(side=='rear')
    seat=c.cut(seat,axis_probe(side,134,start,M4_RELIEF_D/2),axis_probe(side,start-.05,143,2.2))
    return c.cut(seat,seat_path(side).solid(CHANNEL),load_slot(side))


@dataclass
class Module:
    side: str
    arm: object
    seat: object
    bolts: list
    inserts: list

    def items(self):
        return {'arm':self.arm,'seat':self.seat, 'bolt1':self.bolts[0],
                'bolt2':self.bolts[1], 'insert1':self.inserts[0], 'insert2':self.inserts[1]}


def make(side,p):
    base=p[str(BASES[side]+int(side=='rear'))]
    arm,seat=make_arm(side,base),make_seat(side,base)
    brass,screws=[],[]
    for station in (M3_AT,-M3_AT):
        bolt,insert,through,blind=fasteners(side,station)
        arm=c.cut(arm,through)
        seat=c.cut(seat,blind)
        screws.append(bolt)
        brass.append(insert)
    m=Module(side,arm,seat,screws,brass)
    for shape in m.items().values():
        shape_ok(shape)
    return m
