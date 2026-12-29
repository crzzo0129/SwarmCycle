"""Crowned WHEELTEC fit profile. Axial y and distance r from the axle, in mm.

The two arcs on each side share their outward normal at the join. Only the
outer arcs roll on the ground. Side recesses stay below the shoulder root.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Crown:
    diameter: float = 152.0
    width: float = 46.0
    crown_radius: float = 50.0
    shoulder_radius: float = 7.0
    rim_radius: float = 53.0

    def __post_init__(self):
        if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
               for v in vars(self).values()):
            raise ValueError("Finite positive tyre dimensions required")
        if not self.shoulder_radius < self.width/2 < self.crown_radius:
            raise ValueError("Expected shoulder radius < half width < crown radius")
        if self.side_r <= self.rim_radius+2:
            raise ValueError("Crown leaves no sidewall above the rim")

    @property
    def center_r(self):
        return self.diameter/2 - self.crown_radius

    @property
    def side_y(self):
        return self.width/2 - self.shoulder_radius

    @property
    def side_r(self):
        return self.center_r + math.sqrt((self.crown_radius-self.shoulder_radius)**2 - self.side_y**2)

    @property
    def transition(self):
        return math.asin(self.side_y/(self.crown_radius-self.shoulder_radius))

    @property
    def join_y(self):
        return self.crown_radius*math.sin(self.transition)

    def point(self, normal):
        """Surface point (y, r) at signed meridian normal angle, from the equator."""
        if not math.isfinite(normal) or abs(normal) > math.pi/2+1e-12:
            raise ValueError("Meridian normal must be within +/-90 degrees")
        if abs(normal) <= self.transition:
            yc, rc, radius = 0., self.center_r, self.crown_radius
        else:
            yc, rc, radius = math.copysign(self.side_y,normal), self.side_r, self.shoulder_radius
        return yc+radius*math.sin(normal), rc+radius*math.cos(normal)

    def radius(self, y):
        if not math.isfinite(y) or abs(y)>self.width/2:
            raise ValueError("Axial station outside tyre")
        if abs(y) <= self.join_y:
            return self.center_r + math.sqrt(self.crown_radius**2-y*y)
        return self.side_r + math.sqrt(max(0.,self.shoulder_radius**2-(abs(y)-self.side_y)**2))

    def contact(self, angle_deg):
        """Rigid, unloaded section rotated around +X. Axle centred in world Y."""
        a = math.radians(angle_deg)
        y,r = self.point(-a)
        c,s = math.cos(a), math.sin(a)
        return dict(roll_deg=angle_deg, zone="crown" if abs(a)<=self.transition else "shoulder",
                    tire_y_mm=y, rolling_radius_mm=r, axle_height_mm=r*c-y*s,
                    world_y_from_axle_mm=y*c+r*s)

    def pockets(self):
        """Pitch radii, pocket radii, offsets in a 20° sector. All are estimates."""
        scale = min(1.,(self.side_r-self.rim_radius)/13)
        return [(self.rim_radius+d*scale, r*scale, clock)
                for d,r,clock in ((6.5,5.25,0.),(3.2,1.65,10.),(9.35,2.05,10.))]

    @property
    def pocket_depth(self):
        return self.width/2 - 3.

    def summary(self):
        return dict(diameter_mm=self.diameter, width_mm=self.width,
                    crown_radius_mm=self.crown_radius, shoulder_radius_mm=self.shoulder_radius,
                    crown_center_r_mm=self.center_r, rim_radius_mm=self.rim_radius,
                    join_y_r_mm=list(self.point(self.transition)), join_normal_deg=math.degrees(self.transition),
                    shoulder_center_y_r_mm=[self.side_y,self.side_r],
                    pockets_per_side=18*len(self.pockets()), pocket_depth_mm=self.pocket_depth,
                    pocket_pitch_radius_hole_radius_phase=self.pockets(),
                    meridian_y_r_mm=[[y,self.radius(y)] for y in [0,5,10,15,self.join_y,20,self.width/2] if y<=self.width/2],
                    notes="Unloaded fit estimate. Crown, shoulders, side cavities and bead are not measured.")


def smooth_tire(b, profile):
    """Revolve an exact circular-arc wire about the vehicle Y axle."""
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
    from OCP.gp import gp_Ax1
    p = profile
    def pt(y, r):
        return b.gp_Pnt(0.,y,b.WHEEL_Z+r)
    def arc(u,v):
        return b.BRepBuilderAPI_MakeEdge(b.GC_MakeArcOfCircle(
            pt(*p.point(u)),pt(*p.point((u+v)/2)),pt(*p.point(v))).Value()).Edge()
    wire=b.BRepBuilderAPI_MakeWire()
    t=p.transition
    for u,v in [(-math.pi/2,-t),(-t,t),(t,math.pi/2)]:
        wire.Add(arc(u,v))
    inner=p.rim_radius
    w=p.width/2
    for first,last in [((w,p.side_r),(w,inner)), ((w,inner),(-w,inner)), ((-w,inner),(-w,p.side_r))]:
        wire.Add(b.BRepBuilderAPI_MakeEdge(pt(*first),pt(*last)).Edge())
    face=b.BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    axis=gp_Ax1(pt(0.,0.), b.gp_Dir(*b.Y))
    return BRepPrimAPI_MakeRevol(face,axis).Shape()


def tire(b, profile):
    """Pocket both faces, leaving an uninterrupted crown and a middle web."""
    p=profile
    blank=smooth_tire(b,p)
    cutters=[]
    for side in [-1,1]:
        for pitch,r,phase in p.pockets():
            center_y=-p.width/2-1 if side<0 else p.width/2-p.pocket_depth
            clock=math.radians(phase+(10 if side>0 else 0))
            cutters.extend(b.bolt_circle((0,center_y,b.WHEEL_Z),b.Y,pitch*2,18,r,p.pocket_depth+1,clock))
    cut=b.cut(blank,b.compound(cutters))
    solids=b.TopExp_Explorer(cut,b.TopAbs_SOLID)
    if not solids.More():
        raise ValueError("Tire cut failed")
    result=solids.Current()
    solids.Next()
    if solids.More() or not b.BRepCheck_Analyzer(result).IsValid():
        raise ValueError("Tire must be a single valid solid")
    return result


def tire_and_rim(b, wheel):
    """Split W0 for inspection and rendering without inventing a mass split."""
    solids=b.TopExp_Explorer(wheel,b.TopAbs_SOLID)
    parts=[]
    while solids.More():
        parts.append(solids.Current())
        solids.Next()
    if len(parts)!=2:
        raise ValueError("Expected one tyre and one rim")
    return sorted(parts,key=lambda s:b.shape_bounds(s)[0])
