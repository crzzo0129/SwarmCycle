"""Independent round-trip check against the original XCAF STEP definitions.

Use shape integrals and section rays instead of coincident-face boolean subtraction.
The latter is ill-conditioned on trimmed toroidal surfaces exchanged as splines.
"""
from __future__ import annotations
import argparse
from pathlib import Path
import json
import math
import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Lin,gp_Pnt,gp_Dir
from OCP.STEPControl import STEPControl_Reader

from ...geometry import c,b,shape_ok
from .catalog import SOURCE,catalogue
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepAdaptor import BRepAdaptor_Surface
from .layout import Item,all_items,leads,check_manifest
from .wire import path


def load_step(file):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(file.resolve()))!=1:
        raise OSError(file)
    reader.TransferRoots()
    return reader.OneShape()


def integrals(g):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(g,props,1.e-8)
    return float(props.Mass()),tuple(props.CentreOfMass().Coord())


def raytrace(g):
    inter = IntCurvesFace_ShapeIntersector()
    inter.Load(g,1.e-7)
    def trace(pt,unit):
        inter.Perform(gp_Lin(gp_Pnt(*map(float,pt)),gp_Dir(*map(float,unit))),-500.,500.)
        if not inter.IsDone():
            raise RuntimeError("Section failed")
        vals = sorted(inter.WParameter(i) for i in range(1,inter.NbPnt()+1))
        # Shared end faces between two successive gauge segments cancel.
        edges = []
        for value in vals:
            if edges and abs(value-edges[-1])<1.e-5:
                edges.pop()
            else:
                edges.append(value)
        return edges
    def face_at(value):
        j = min(range(1,inter.NbPnt()+1),key=lambda i:abs(value-inter.WParameter(i)))
        return inter.Face(j)
    trace.face_at = face_at
    return trace


def radical_inverse(i,k):
    v,h = 0.,1./k
    while i:
        i,r = divmod(i,k)
        v += h*r
        h /= k
    return v


def shots(g,key,n):
    xyz = np.asarray(c.bb(g)).reshape(2,3)
    if key.startswith("J"):
        # Route-aware shots through the centre of each wire piece. Oblique rays
        # avoid planes of symmetry and tangent contacts at neighbouring bends.
        route,rad = path(key)
        normal = np.array([.319,-.521,.792])
        for j,seg in enumerate(route.segments):
            for frac in [.203,.421,.816]:
                if len(seg)==2:
                    start,end = seg
                    point = start+frac*(end-start)
                    tangent = end-start
                else:
                    o,x,y,a = seg
                    co,si = math.cos(frac*a),math.sin(frac*a)
                    point = o+x*co+y*si
                    tangent = y*co-x*si
                direction = np.cross(tangent,normal)
                w = direction/np.linalg.norm(direction)
                yield point,w
                yield point,np.cross(w,tangent)/np.linalg.norm(tangent)
        return
    for i in range(1,n+1):
        # A low-discrepancy grid cuts from three directions on the same point.
        frac = np.array([radical_inverse(i+37,m) for m in [2,3,5]])
        point = xyz[0]+(.00017+.9996*frac)*(xyz[1]-xyz[0])
        for axis in np.eye(3):
            yield point,axis


def compare(s,t,key,n):
    v,m = integrals(s)
    w,k = integrals(t)
    cs,ct = raytrace(s),raytrace(t)
    max_err, max_surface = 0., 0.
    worst = None
    bad = []
    nhit,nr = 0,0
    for point,axis in shots(t,key,n):
        nr += 1
        a,b0 = cs(point,axis),ct(point,axis)
        if not a and not b0:
            continue
        nhit += 1
        if len(a)!=len(b0):
            if len(bad)<8:
                bad.append([np.asarray(point).round(6).tolist(),np.asarray(axis).round(5).tolist(),
                            [round(u,6) for u in a],[round(u,6) for u in b0]])
        else:
            for i,j in zip(a,b0):
                err = abs(i-j)
                if err > .00001:
                    fs,ft = cs.face_at(i),ct.face_at(j)
                    def point_at(q):
                        return BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float,point+axis*q))).Vertex()
                    gap = max(c.distance(point_at(i),ft),c.distance(point_at(j),fs))
                    if err>max_err:
                        worst = [np.asarray(point+axis*j).round(6).tolist(),
                                 BRepAdaptor_Surface(fs).GetType().name,
                                 BRepAdaptor_Surface(ft).GetType().name,gap]
                else:
                    gap = err
                max_surface = max(max_surface,gap)
                max_err = max(max_err,err)
    return {"sw_volume":v,"ref_volume":w,"delta_mm3":v-w,"rel":abs(1-v/w),
            "centroid_mm":math.dist(m,k),"rays":nr,"through":nhit,
            "edge_mm":max_err,"surface_bound_mm":max_surface,"worst":worst,"mismatches":bad}


def report(scratch,subset=None,force=False,dense=512):
    check_manifest()
    base = {l.split()[0]:g for l,g in c.leaves(SOURCE/"split_docks.step")}
    extra = {l.split()[0]:g for l,g in c.leaves(SOURCE/"reserve.step")}
    specs = {s.key:s for s in catalogue()}
    items = all_items() + [i for i in leads(True) if i.key.endswith("-S")]
    items.append(Item("MF-058B",("157",),(-128,0,295)))
    assert set(base)=={k for item in all_items() for k in item.refs}
    assert len(extra)==8
    loaded = {}
    log = scratch/"sections.json"
    rows = json.loads(log.read_text(encoding="utf-8")) if log.is_file() else {}
    def record():
        log.write_text(json.dumps(rows,ensure_ascii=False,indent=1),encoding="utf-8")
    for item in items:
        key = item.key
        file = scratch/(key+".step")
        label = key+"/"+item.refs[0]
        if (subset and key not in subset) or not file.is_file():
            continue
        if not force and label in rows and rows[label].get("mtime")==file.stat().st_mtime_ns:
            continue
        if key not in loaded:
            loaded[key] = load_step(file)
            shape_ok(loaded[key],specs[key].bodies)
        x,y,z,yaw,roll = item.transform()
        s = c.move(loaded[key],x=x,y=y,z=z,yaw=yaw,rot_x=roll)
        ref = [extra[k] if key.endswith("-S") and k.endswith("cabin") else base[k] for k in item.refs]
        t = b.compound(ref) if len(ref)>1 else ref[0]
        if key=="MF-058B":
            t = c.cut(t,c.cyl((-128.,0.,288.),b.Z,3.15,14.))
        count = dense if key.startswith(("MF-05","REF-M6","REF-PCB")) else min(dense,96)
        val = compare(s,t,key,count)
        val.update(mtime=file.stat().st_mtime_ns)
        rows[label] = val
        record()
        print(f"{label} dv {val['delta_mm3']:.6g} dc {val['centroid_mm']:.6g} "+
              f"rays {val['through']}/{val['rays']} max {val['edge_mm']:.6g} "+
              f"diff {len(val['mismatches'])}",flush=True)
    return rows


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("scratch",type=Path)
    parser.add_argument("parts",nargs="*")
    parser.add_argument("--force",action="store_true")
    args = parser.parse_args()
    report(args.scratch,args.parts,args.force)

