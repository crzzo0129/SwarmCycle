"""3D sketches for the articulated guide and cable gauges.

A Route contains exact circles, even for the optional 20 mm storage bows.
Only the three analytical points of a circle are passed to SOLIDWORKS.
"""
import math

import numpy as np

from .native import MM, NULL, named, pair


def path_3d(p, route, transform, label, *, guide=False):
    doc, sm = p.doc, p.sm
    doc.ClearSelection2(True)
    sm.Insert3DSketch(True)
    sm.AddToDB = True
    sketch = sm.ActiveSketch

    def at(vec):
        return tuple(float(x)*MM for x in transform(vec))

    def select(*items):
        doc.ClearSelection2(True)
        for k, item in enumerate(items):
            if not item.Select4(k>0, NULL):
                raise RuntimeError(label + " selection")

    def constrain(kind, *items):
        select(*items)
        doc.SketchAddConstraints("sg"+kind)
        doc.ClearSelection2(True)

    def measure(seg, radius, pos, value, name):
        if radius:
            select(seg)
            display = doc.AddRadialDimension2(*pos)
        else:
            select(*pair(seg))
            display = doc.AddDimension2(*pos)
        if display is None:
            raise RuntimeError(label+" missing "+name)
        d = display.GetDimension2(0)
        d.Name = name
        if d.DrivenState != 2 or abs(d.SystemValue/MM-value)>1.e-5:
            raise RuntimeError(f"{label} {name}: {d.SystemValue/MM}")
        doc.ClearSelection2(True)

    entities, arcs = [], []
    for seg in route.segments:
        if len(seg)==2:
            item = sm.CreateLine(*at(seg[0]),*at(seg[1]))
        else:
            o, x, y, a = seg
            def point(t):
                return o+x*math.cos(t)+y*math.sin(t)
            item = sm.Create3PointArc(*at(point(0)), *at(point(a)), *at(point(a/2)))
            if item is None or abs(item.GetRadius/MM-np.linalg.norm(x)) > 1.e-5:
                raise RuntimeError(f"{label} arc {len(arcs)+1}")
            arcs.append((item,float(np.linalg.norm(x)),at(o+1.55*(point(a/2)-o))))
        if item is None:
            raise RuntimeError(label + " segment")
        entities.append(item)
    for first, second in zip(entities,entities[1:]):
        # AddToDB does not always merge adjacent endpoints in spatial sketches.
        constrain("MERGEPOINTS",first.GetEndPoint2,second.GetStartPoint2)
        constrain("TANGENT",first,second)
    for i,(item,r,pos) in enumerate(arcs):
        name = ("磁座转弯半径","垂直下引半径")[i] if guide else f"弯曲半径{i+1:02d}"
        measure(item,True,pos,r,name)
    if guide:
        # The two points describe the magnet's fixed radial outlet. Leave the
        # adjoining radii, straight lengths and discharge tangent independent.
        for anchor in pair(entities[0]):
            constrain("FIXED",anchor)
        constrain("ALONGX3D",entities[2])
        constrain("ALONGZ3D",entities[4])
        measure(entities[2],False,(-.001,.023,-.015),.5,"转弯间直段")
        measure(entities[4],False,(-.016,.018,-.025),2.,"出线直段")
    else:
        # Fixed outlet and connector stations, free interior routing handles.
        constrain("FIXED",entities[0].GetStartPoint2)
        constrain("FIXED",entities[-1].GetEndPoint2)
    state = sketch.GetConstrainedStatus
    if (guide and state!=3) or state not in (2,3):
        raise RuntimeError(f"{label} 3D sketch state {state}")
    length = sum(x.GetLength for x in entities)/MM
    if abs(length-route.length)>1.e-4:
        raise RuntimeError(f"{label}: {length} != {route.length}")
    doc.ClearSelection2(True)
    sm.Insert3DSketch(True)
    p.sketches.append((label,state))
    return named(doc.FeatureByPositionReverse(0),label)
