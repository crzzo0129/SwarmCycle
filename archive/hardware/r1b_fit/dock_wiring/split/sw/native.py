"""Small, checked SolidWorks COM primitives. Public lengths are in mm.

All profiles are sketches. Only the construction axes and planes are hidden.
No imported bodies, external references or invocation of FeatureWorks.
"""
from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import pythoncom
import win32com.client as com

from hardware.scripts.solidworks.sw_api import PartBuilder, PLANE_BY_AXIS

NULL = pythoncom.Nothing
MM = 1.e-3


def feature_chain(first):
    while first is not None:
        yield first
        first = first.GetNextFeature


def dimensions(feat):
    view = feat.GetFirstDisplayDimension
    while view is not None:
        d = view.GetDimension2(0)
        if d is not None and d.FullName.split("@")[1] == feat.Name:
            yield d
        view = feat.GetNextDisplayDimension(view)


def rename(feat, mapping):
    """Keep dimensions local to the owner, even for an absorbed/shared sketch."""
    for d in dimensions(feat):
        old = d.FullName.split("@")[0]
        if old in mapping:
            d.Name = mapping[old]


def named(feat, name):
    if feat is None:
        raise RuntimeError("Feature failed: " + name)
    feat.Name = name
    if feat.Name != name:
        raise RuntimeError(f"Feature name {feat.Name!r} != {name!r}")
    return feat


def pair(x):
    return x.GetStartPoint2, x.GetEndPoint2


def uv(axis, a, b):
    # a,b correspond to Y,Z on X; X,Z on Y; X,Y on Z. D is the tilted X,r plane.
    return {"X": (-b, a), "Y": (a, -b), "Z": (a, b), "D": (a, b)}[axis]


class Sketch:
    """A planar sketch in local (u,v). Display annotation positions in model space."""
    def __init__(self, owner, axis, name):
        self.owner = owner
        self.doc = owner.doc
        self.sm = owner.sm
        self.name = name
        self.axis = axis
        self.doc.ClearSelection2(True)
        if axis == "D":
            assert owner.diagonal.Select2(False, 0)
        else:
            owner.plane(axis)
        self.sm.InsertSketch(True)
        self.sk = self.sm.ActiveSketch
        self.sm.AddToDB = True
        self.inv = self.sk.ModelToSketchTransform.Inverse.ArrayData
        self.ori = owner.origin
        self.names = set()

    def select(self, *items):
        self.doc.ClearSelection2(True)
        for i, obj in enumerate(items):
            if not obj.Select4(i > 0, NULL):
                raise RuntimeError(f"{self.name} selection {i} failed")

    def relation(self, kind, *items):
        self.select(*items)
        self.doc.SketchAddConstraints("sg" + kind)
        self.doc.ClearSelection2(True)

    def align(self, direction, a, b):
        # direction 0 means equal U, direction 1 equal V.
        self.relation(("VERTICALPOINTS2D", "HORIZONTALPOINTS2D")[direction], a, b)

    def place(self, u, v):
        a = self.inv
        return tuple(float((u*a[k] + v*a[3+k])*MM+a[9+k]) for k in range(3))

    def dim(self, mode, entities, name, pos, value=None):
        self.select(*entities)
        method = {"u": "AddHorizontalDimension2", "v": "AddVerticalDimension2",
                  "r": "AddRadialDimension2", "d": "AddDiameterDimension2"}[mode]
        display = getattr(self.doc, method)(*self.place(*pos))
        if display is None:
            raise RuntimeError(f"{self.name}: missing {name} {mode}")
        dim = display.GetDimension2(0)
        if name in self.names:
            raise ValueError(f"Duplicate {name} in {self.name}")
        self.names.add(name)
        dim.Name = name
        if dim.DrivenState != 2 or (value is not None and
                                    abs(dim.SystemValue/MM-abs(value)) > 1.e-5):
            raise RuntimeError(f"{self.name}: {name} = {dim.SystemValue/MM}, expected {value}")
        self.doc.ClearSelection2(True)
        return dim

    def linear(self, di, a, b, name, value, pos):
        if abs(value) < 1.e-8:
            self.align(di, a, b)
        else:
            self.dim("uv"[di], (a, b), name, pos, value)

    def coord(self, point, u, v, labels, gap=6):
        if max(abs(u), abs(v)) < 1.e-8:
            self.relation("COINCIDENT", self.ori, point)
        else:
            self.linear(0, self.ori, point, labels[0], u, (u/2, min(v, 0)-gap))
            self.linear(1, self.ori, point, labels[1], v, (min(u, 0)-gap, v/2))

    def line(self, a, b, aux=False):
        q = self.sm.CreateLine(a[0]*MM, a[1]*MM, 0., b[0]*MM, b[1]*MM, 0.)
        if q is None:
            raise RuntimeError((self.name, "line", a, b))
        if aux:
            q.ConstructionGeometry = True
        return q

    def arc(self, a, middle, b):
        q = self.sm.Create3PointArc(a[0]*MM, a[1]*MM, 0., b[0]*MM, b[1]*MM, 0.,
                                    middle[0]*MM, middle[1]*MM, 0.)
        if q is None:
            raise RuntimeError((self.name, "arc", a, middle, b))
        return q

    def rectangle(self, a0, b0, a1, b1, labels=("宽度", "高度"), base=("起点横距", "起点纵距")):
        """Centred rectangles use one midpoint relation. Others use two ordinate dimensions."""
        bounds = list(zip(uv(self.axis, a0, b0), uv(self.axis, a1, b1)))
        (x0, x1), (y0, y1) = [sorted(t) for t in bounds]
        if self.axis == "X":
            labels, base = labels[::-1], base[::-1]
        centered = max(abs(x0+x1), abs(y0+y1)) < 1.e-7
        if centered:
            rec = self.sm.CreateCenterRectangle(0., 0., 0., x1*MM, y1*MM, 0.)
            self.relation("ATMIDDLE", self.ori, rec[-1])
            first, last = pair(rec[-1])
        else:
            rec = self.sm.CreateCornerRectangle(x0*MM, y0*MM, 0., x1*MM, y1*MM, 0.)
            # Use the two opposite corners, picking the one nearest the origin first.
            pts = [p for line in rec[:4] for p in pair(line)]
            def point(x, y):
                return min(pts, key=lambda q: abs(q.X/MM-x)+abs(q.Y/MM-y))
            x, y = min((x0,x1),key=abs), min((y0,y1),key=abs)
            first, last = point(x,y), point(x0+x1-x, y0+y1-y)
            self.coord(first, x, y, base)
        for i, edge in enumerate(rec[:4]):
            self.relation(("HORIZONTAL","VERTICAL")[i % 2], edge)
        self.dim("u", (first,last), labels[0], ((x0+x1)/2, y1+5), x1-x0)
        self.dim("v", (first,last), labels[1], (x1+5, (y0+y1)/2), y1-y0)
        return rec

    def circle(self, p, diameter, label, *, position=True, same=None, gap=5):
        u, v = p
        q = self.sm.CreateCircleByRadius(u*MM, v*MM, 0., diameter*MM/2)
        if q is None:
            raise RuntimeError((self.name, "circle", p, diameter))
        if position:
            self.coord(q.GetCenterPoint2, u, v, ("中心横距", "中心纵距"), diameter/2+gap)
        if same is None:
            r = diameter/2+gap
            self.dim("d", (q,), label, (u+r*.85, v+r*.65), diameter)
        else:
            self.relation("SAMELENGTH", q, same)
        return q

    def ring(self, a, b, od, bore=0., label="外径"):
        c = uv(self.axis, a, b)
        q = self.circle(c, od, label)
        if bore:
            # AddToDB coalesces the common centre of concentric circles.
            inner = self.sm.CreateCircleByRadius(*[x*MM for x in c], 0., bore*MM/2)
            self.dim("d", (inner,), "内径", (c[0]-od*.55-4, c[1]-od*.45-3), bore)
        return q

    def grid(self, half_a, half_b, diameter, diagonal_only=False):
        """Equal holes on a centred bolt pattern. Edit both pitches in the sketch."""
        w, h = map(abs, uv(self.axis, half_a, half_b))
        s = -1 if self.axis in ("X", "Y") else 1
        a, b = (-w, -h*s), (w,h*s)
        q0 = self.circle(a, diameter, "孔径", position=False)
        self.circle(b, diameter, "", position=False, same=q0)
        diagonal = self.line(a, b, aux=True)
        self.relation("ATMIDDLE", self.ori, diagonal)
        p0, p1 = pair(diagonal)
        labels = ("横向孔距","纵向孔距") if self.axis != "X" else ("高度孔距","横向孔距")
        self.dim("u", (p0,p1), labels[0], (0,-h-diameter-5), w*2)
        self.dim("v", (p0,p1), labels[1], (-w-diameter-5,0), h*2)
        if not diagonal_only:
            for x,y,f,g in [(a[0],b[1],p0,p1),(b[0],a[1],p1,p0)]:
                q = self.circle((x,y), diameter, "", position=False, same=q0)
                self.align(0, f, q.GetCenterPoint2)
                self.align(1, g, q.GetCenterPoint2)

    def done(self, full=True):
        status = self.sk.GetConstrainedStatus
        if (full and status != 3) or status not in (2,3):
            raise RuntimeError(f"{self.name}: sketch status {status}")
        self.doc.ClearSelection2(True)
        self.sm.InsertSketch(True)
        ft = named(self.doc.FeatureByPositionReverse(0), self.name)
        self.owner.sketches.append((self.name, status))
        return ft


    def profiles(self, polygons, names=None, arcs=None):
        """Analytic straight edges with coincident vertices and shared ordinates.

        Opposite vertices on centred outlines are constrained by a construction
        diagonal. Duplicate X or Y stations use alignment, never duplicate dimensions.
        """
        points, refs = [], {}
        round_edges = []
        for loop,polygon in enumerate(polygons):
            pp = [uv(self.axis, *p) for p in polygon]
            for j,(a,b) in enumerate(zip(pp, pp[1:]+pp[:1])):
                if arcs and (loop,j) in arcs:
                    middle,radius = arcs[loop,j]
                    seg = self.arc(a,uv(self.axis,*middle),b)
                    round_edges.append((seg,radius))
                    ref = min(pair(seg),key=lambda v:math.dist(a,(v.X/MM,v.Y/MM)))
                else:
                    seg = self.line(a,b)
                    ref = seg.GetStartPoint2
                points.append(a)
                refs[a] = ref
        for n,(arc,radius) in enumerate(round_edges,1):
            self.dim("r",(arc,),"拱口半径"+str(n),(5*n,3),radius)
        groups = [{}, {}]
        for i in (0,1):
            for a in points:
                k = round(a[i],8)
                if k in groups[i]:
                    self.align(i, groups[i][k], refs[a])
                else:
                    groups[i][k] = refs[a]
        dimmed = [set(), set()]
        pairs = [[],[]]
        for a in points:
            b = (-a[0],-a[1])
            if b not in refs or min(map(abs,a)) < 1.e-7:
                continue
            if any(round(a[i],8) in dimmed[i] for i in (0,1)):
                continue
            axis = self.line(a, b, aux=True)
            self.relation("ATMIDDLE", self.ori, axis)
            for i in (0,1):
                k = round(a[i],8)
                pairs[i].append((-abs(k),abs(k)))
                dimmed[i].update((k,-k))
        for i in (0,1):
            group = groups[i]
            first = min([0.]+list(groups[1-i]))
            ordinates = pairs[i] + [(None,k) for k in sorted(group) if k not in dimmed[i]]
            idx = 0
            for a,b in ordinates:
                if b == 0:
                    self.align(i, self.ori, group[b])
                    continue
                idx += 1
                start = a or 0.
                pos = ((start+b)*.5, first-4.5*idx)
                label = ("横向","纵向")[i] + ("全距" if a is not None else "位置")+str(idx)
                if names:
                    label = names.get((i,idx),label)
                self.linear(i, self.ori if a is None else group[a], group[b],
                            label,b-start,pos[::-1] if i else pos)


class Part(PartBuilder):
    def __init__(self, sw, doc):
        super().__init__(SimpleNamespace(sw=sw), doc)
        self.sw, self.fm, self.sm = sw, doc.FeatureManager, doc.SketchManager
        datum = next(f for f in feature_chain(doc.FirstFeature)
                     if f.GetTypeName2 == "OriginProfileFeature")
        self.origin = datum.GetSpecificFeature2.GetSketchPoints2[0]
        self.diagonal = None
        self.sketches = []
        self.count = 0
        self.names = []

    def plane(self, axis, add=False, mark=0):
        ok = self.doc.Extension.SelectByID2(PLANE_BY_AXIS[axis], "PLANE",
                                            0.,0.,0., add, mark, NULL, 0)
        if not ok:
            raise RuntimeError("Cannot select " + PLANE_BY_AXIS[axis])

    def profile(self, axis, label):
        return Sketch(self, axis, "截面_" + label)

    def hide(self, f, sketch=False):
        f.Select2(False, 0)
        if sketch:
            self.doc.BlankSketch()
        else:
            self.doc.BlankRefGeom()
        self.doc.ClearSelection2(True)

    def tilted(self):
        """45 degree radial plane around +X. +v is (+Y-Z)/sqrt(2)."""
        self.doc.ClearSelection2(True)
        self.plane("Z")
        self.plane("Y",True)
        if not self.doc.InsertAxis2(True):
            raise RuntimeError("No shaft axis")
        axle = named(self.doc.FeatureByPositionReverse(0), "连杆中心轴")
        self.hide(axle)
        self.plane("Z")
        axle.Select2(True,1)
        if self.fm.InsertRefPlane(16|256,math.pi/4,4,0.,0,0.) is None:
            raise RuntimeError("No wire plane")
        self.diagonal = named(self.doc.FeatureByPositionReverse(0), "线道径向基准面")
        rename(self.diagonal, {"D1":"线道方位角"})
        self.hide(self.diagonal)

    def add(self, feat, label, mapping=None):
        self.count += 1
        tag = f"{self.count:02d} {label}"
        named(feat,tag)
        if mapping:
            rename(feat,mapping)
        self.names.append(tag)
        self.doc.ClearSelection2(True)
        return feat

    def solid(self, sk, start, end, label, *, cut=False, slope=0., merge=True,
              size=None, mid=None, startname="起面偏距"):
        """Extrude/cut in increasing axis direction. Symmetric stock uses mid-plane."""
        if mid is None:
            mid = abs(start+end)<1.e-8 and not slope
        if end <= start:
            raise ValueError((start,end,label))
        f = sk.done()
        self.doc.ClearSelection2(True)
        assert f.Select2(False,0)
        offset = 0. if mid else start
        t0 = 3 if abs(offset)>1.e-8 else 0
        angle = math.atan(abs(slope))
        args = (True,False,cut,6 if mid else 0,0,(end-start)*MM,0.,
                bool(slope),False,slope>0,False,angle,0.,False,False,False,False)
        base = (t0,abs(offset)*MM,offset<0.)
        if cut:
            feature = self.fm.FeatureCut3(*args, False,True,True,True,True,False,*base)
        else:
            feature = self.fm.FeatureExtrusion2(*args,merge,True,True,*base)
        depth = size or ("切除深度" if cut else "拉伸长度")
        return self.add(feature, label, {"D1":depth, "D19":startname, "D3":"拔模角"})

    def rect(self, axis, start, end, a0, b0, a1, b1, label, labels=("宽度","高度"), **kw):
        s = self.profile(axis,label)
        s.rectangle(a0,b0,a1,b1,labels)
        return self.solid(s,start,end,label,**kw)

    def slab(self, start,end,half_y,half_z,label,**kw):
        return self.rect("X",start,end,-half_y,-half_z,half_y,half_z,label,**kw)

    def round(self, axis,start,end,diameter,label, *, a=0.,b=0., bore=0.,
              dim=None, **kw):
        s = self.profile(axis,label)
        s.ring(a,b,diameter,bore,dim or ("孔径" if kw.get("cut") else "外径"))
        return self.solid(s,start,end,label,**kw)

    def loops(self, axis,start,end,profiles,label, *, names=None, **kw):
        s = self.profile(axis,label)
        s.profiles(profiles,names)
        return self.solid(s,start,end,label,**kw)

    def poly(self, axis,start,end,points,label,**kw):
        return self.loops(axis,start,end,[points],label,**kw)

    def holes(self,start,end,half_y,half_z,diam,label,diag=False):
        sk = self.profile("X",label)
        sk.grid(half_y,half_z,diam,diag)
        return self.solid(sk,start,end,label,cut=True)

    def sweep(self, path, diameter, label, *, cut=False, merge=True, dim=None):
        """Circular-profile sweep. The same absorbed sketch may guide boss and cut."""
        self.doc.ClearSelection2(True)
        if not path.Select2(False,4):
            raise RuntimeError("Sweep path selection " + label)
        data = self.fm.CreateDefinition(18 if cut else 17)
        data.CircularProfile = True
        data.CircularProfileDiameter = diameter*MM
        data.Merge = merge
        # Set during creation; retroactive edits can retain a smoothed spline.
        # The arcs and tangency constraints remain in the shared driving sketch.
        data.MaintainTangency = False
        data.MergeSmoothFaces = False
        data.AlignWithEndFaces = False
        data.FeatureScope = True
        data.AutoSelect = True
        f = self.fm.CreateFeature(data)
        return self.add(f,label,{"D3":dim or ("线孔直径" if cut else "护管外径")})

    def revolve(self, sk, label, *, cut=False):
        f = sk.done()
        self.doc.ClearSelection2(True)
        assert f.Select2(False,0)
        q = self.fm.FeatureRevolve2(True,True,False,cut,False,False,0,0,2*math.pi,0.,
                                    False,False,0.,0.,0,0.,0.,True,True,True)
        return self.add(q,label,{"D1":"回转角"})

    def props(self, values):
        mgr = self.doc.Extension.CustomPropertyManager("")
        for k,v in values.items():
            mgr.Add3(k,30,str(v),1)

    def finish(self, path, exchange=None):
        self.sm.AddToDB = False
        self.doc.ClearSelection2(True)
        if not self.doc.ForceRebuild3(False):
            raise RuntimeError("Rebuild failed " + str(path))
        present(self.doc,Path(path).stem.split("_")[0])
        for filename in [path,exchange]:
            if filename:
                filename = Path(filename).resolve()
                filename.parent.mkdir(exist_ok=True,parents=True)
                rc = self.doc.SaveAs3(str(filename),0,2)
                if rc or not filename.is_file():
                    raise RuntimeError((filename,rc))


def present(doc, key=""):
    """Use a Z-up saved camera. Leave the user's global SOLIDWORKS preferences alone."""
    x,y,z = .78,.63,.40
    if key.startswith("REF-") and key!="REF-M6":
        x,y,z = .29,-1.,.29
    elif key in ("REF-M6","all","service"):
        x,y,z = .8,-.65,.62
    elif key.startswith("MF-058") or key=="MF-060R":
        x,y,z = .7,.7,.58
    elif key.startswith("J") and key not in ("J3-OUT","J3-IN","J3-U"):
        x,y,z = .35,-.9,.76
    elif key in ("J3-U","J3-IN"):
        x,y,z = .35,-1.,.2
    a,b = x/math.hypot(x,y),y/math.hypot(x,y)
    h = math.sqrt(1-z*z)
    arr = [-b,-a*z,a*h,a,-b*z,b*h,0.,h,z,0.,0.,0.,1.,0.,0.,0.]
    view = doc.ActiveView
    orientation = view.Orientation3
    orientation.ArrayData = com.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,arr)
    view.Orientation3 = orientation
    doc.SetUserPreferenceToggle(6,False)  # swDisplayOrigins, this document only
    doc.ClearSelection2(True)
    doc.ViewZoomtofit2()
    doc.GraphicsRedraw2()

