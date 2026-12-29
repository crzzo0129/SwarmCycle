"""Tangent circular bends in vehicle coordinates. All dimensions in mm.
This is a clearance study only. No edits are made to released assemblies.
"""
from __future__ import annotations

import math
import numpy as np
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2
from OCP.BRepPrimAPI import BRepPrimAPI_MakeTorus

from .geometry import b, c, cylinder, axis_probe, world, BASES, PIVOT, ROT, Z, shape_ok

EXIT = 145.                    # assumption: radial outlet 3 from the back
JACKET = 1.6                   # clearance gauge for both leads, NOT measured cable
CHANNEL = 2.3                  # nominal clearance 0.7 per side
LEAD = .65                     # Rev B model uses two 1.30 OD samples
LOOP = 78.                     # between guide lips, not the cut length
GUIDE = 4.2                    # outside radius of local reinforcements
DRIVE_R = 1.5                  # tool envelope only, actual recess must be checked
PILOT_R = 1.8                  # separate access, never put the wire through it
STOP = math.degrees(math.asin(9/math.hypot(12.2, 2.5))-math.atan2(2.5, 12.2))
# Keep the outer corner of the tooth tangent to |y| = 9 at 30°.
TOOTH_HALF = (9-12.2*math.sin(math.radians(30)))/math.cos(math.radians(30))
DOWN = np.array([0., 0., -1.])


def unit(v):
    return v / np.linalg.norm(v)


def rotate(point, a):
    t = math.radians(a)
    x, y, z = np.subtract(point, PIVOT)
    return np.add(PIVOT, (x*math.cos(t)-y*math.sin(t), x*math.sin(t)+y*math.cos(t), z))


class Route:
    """Each segment produces an exact solid and the same sampled centreline."""
    def __init__(self, start):
        self.start = self.end = np.asarray(start, float)
        self.t = None
        self.segments = []
        self.length = 0.
        self.radii = []

    def _check(self, t):
        if self.t is not None and np.linalg.norm(self.t-t) > 1e-7:
            raise ValueError(f"Kink at {self.end}")

    def line(self, point):
        point = np.asarray(point, float)
        v = point-self.end
        if np.linalg.norm(v) < 1e-8:
            raise ValueError("Zero-length line")
        self._check(unit(v))
        self.segments.append((self.end, point))
        self.length += float(np.linalg.norm(v))
        self.t, self.end = unit(v), point
        return self

    def bend(self, center, degrees=90, tangent=None):
        center = np.asarray(center, float)
        forward = self.t if tangent is None else unit(np.asarray(tangent, float))
        self._check(forward)
        radial = self.end-center
        r = float(np.linalg.norm(radial))
        if r < 1e-8 or abs(np.dot(radial, forward)) > 1e-7:
            raise ValueError(f"Non-tangent bend at {self.end}")
        a = math.radians(degrees)
        self.segments.append((center, radial, forward*r, a))
        self.end = center + radial*math.cos(a) + forward*r*math.sin(a)
        self.t = forward*math.cos(a) - radial*math.sin(a)/r
        self.radii.append(r)
        self.length += r*a
        return self

    def samples(self, step=3):
        pts = [self.start]
        for seg in self.segments:
            if len(seg)==2:
                pts.append(seg[1])
            else:
                o, x, y, a = seg
                count = int(math.ceil(math.degrees(a)/step))
                pts.extend(o + x*math.cos(t) + y*math.sin(t) for t in np.linspace(0, a, count+1)[1:])
        return np.array(pts)

    def pieces(self, radius):
        for seg in self.segments:
            if len(seg)==2:
                yield cylinder(*seg, radius)
            else:
                o, x, y, a = seg
                ax = gp_Ax2(gp_Pnt(*o), gp_Dir(*np.cross(x,y)), gp_Dir(*x))
                yield BRepPrimAPI_MakeTorus(ax, float(np.linalg.norm(x)), radius, a).Shape()

    def solid(self, radius=JACKET):
        solid = c.fuse(*self.pieces(radius))
        shape_ok(solid)
        if abs(c.vol(solid)-math.pi*radius**2*self.length) > 1e-3:
            raise ValueError("Unexpected tube volume")
        return solid


def point(side, s, r):
    # Right reuses the left arm rolled 180° around its local s axis.
    v = r*math.sqrt(.5)*(-1 if side == "right" else 1)
    return world(side, (s, v, -v))


def corner(side):
    pt = lambda s, r: point(side, s, r)
    if side == "rear":
        p = Route(pt(EXIT, 17)).line(pt(EXIT, 18.5)).bend(pt(EXIT-6.5, 18.5))
        p.line(pt(138, 25)).bend(pt(138, 25)+DOWN*7)
        p.line(p.end+2*DOWN)
    else:
        p = Route(pt(EXIT, 17)).line(pt(EXIT, 18)).bend(pt(EXIT-5.5, 18), 180)
        p.bend(pt(EXIT-23, 18))
    return p


def fixed(side, offset=0.):
    """offset 5 during tightening, then shift the loose leads to the centre."""
    if side == "rear" or not 0 <= offset <= 5:
        raise ValueError((side, offset))
    p = corner(side)
    half = .5*(6-offset)
    a = math.degrees(2*math.atan(half/9))
    radius = (9**2+half**2)/(2*half)
    p.line(point(side, 114, 6)).bend(point(side, 114, 6-radius), a)
    p.bend(point(side, 96, offset+radius), a)
    end = (89 if side == "front" else 76) if offset else (84 if side == "front" else 63)
    return p.line(point(side, end, offset))


def rear_fork():
    pt = lambda s, h: world("rear", (s, 0, h))
    return Route(pt(94, 0)).line(pt(97, 0)).bend(pt(97, -9)).line(pt(106, -16))


def loop(a, length=LOOP):
    """A kinematic family of equal-length U bends, free to twist at both ends."""
    A = rotate(corner("rear").end, a)
    B = rear_fork().end
    radius = np.linalg.norm((B-A)[:2])/2
    transition_z = (A[2]+B[2]+math.pi*radius-length)/2
    if transition_z >= min(A[2],B[2]):
        raise ValueError("U too short for this pose")
    center = [*(.5*(A+B))[:2], transition_z]
    return Route(A).line([*A[:2],transition_z]).bend(center,180).line(B)


def to_board(pin):
    """Continue the pair through the M6 port to the existing Rev B J3 sample ends."""
    y, z = {1:(.85,262.3), 2:(-.85,258.8)}[pin]
    p = Route((-94,y,Z)).line((-77,y,Z)).bend((-77,y,Z-6))
    p.line((-71,y,z+6)).bend((-77,y,z+6)).line((-79,y,z))
    return p.bend((-79,y+6,z)).line((-85,27.6,z))


def hood(side):
    """Keep material around the bend where it would break out of the taper."""
    outer = c.fuse(*list(corner(side).pieces(GUIDE))[1:])
    box = c.move(c.box(118, -27, 259, 22.6, 54, 60), yaw=ROT[side])
    clip = b.BRepAlgoAPI_Common(outer, box)
    if not clip.IsDone():
        raise ValueError("Guide trim failed")
    wall = clip.Shape()
    if side != "rear":
        wall = c.cut(wall, axis_probe(side, 115, 140.8, 4.15))
    shape_ok(wall)
    return wall


def limit_to_30(head):
    """Widen only the tooth, preserving both original stop faces on the fork."""
    tooth = c.box(-120, -TOOTH_HALF, 288.5, 4.2, 2*TOOTH_HALF, 13)
    trial = c.cut(c.fuse(head, tooth), axis_probe("rear", 113, 126, PILOT_R))
    shape_ok(trial)
    return trial


def cut_parts(parts):
    """Guides only, retaining the original travel for the extended cable check."""
    new = {}
    for side, i in BASES.items():
        key = str(i+(side=="rear"))
        groove = cylinder(point(side, EXIT-1.7, 18.1), point(side, 161, 18.1), 2.65)
        if side == "rear":
            cable = corner(side).solid(CHANNEL)
            # Requires strength review. The pilot only works BEFORE bush/pin assembly.
            access = axis_probe(side, 113, 126, PILOT_R)
        else:
            cable = fixed(side).solid(CHANNEL)
            access = cylinder(point(side, 75, 5), point(side, 116, 5), 3.25)
        new[key] = c.cut(c.fuse(parts[key], hood(side)), cable, groove, access)
    foot = cylinder((-106,0,279), (-106,0,284.5), GUIDE)
    new["155"] = c.cut(c.fuse(parts["155"], foot), rear_fork().solid(CHANNEL))
    for solid in new.values():
        shape_ok(solid)
    return new
