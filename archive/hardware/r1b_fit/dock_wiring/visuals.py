"""Generate offline views from actual solid contours and assemblies in mm."""
from __future__ import annotations

import json
import numpy as np

from .geometry import b, c, HERE, STEP, Z, digest, sources
from .routes import LOOP, JACKET, corner, rear_fork, fixed, to_board
from .export import COL, style

from OCP.BRepTools import BRepTools_WireExplorer
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.TopAbs import TopAbs_WIRE
from OCP.GeomAbs import GeomAbs_Line
def section(shape, y=0):
    path = b.BRepBuilderAPI_MakePolygon()
    for x,z in ((-165,260),(-79,260),(-79,330),(-165,330)):
        path.Add(b.gp_Pnt(x,y,z))
    path.Close()
    face = b.BRepBuilderAPI_MakeFace(path.Wire()).Face()
    section = b.BRepAlgoAPI_Common(shape,face)
    if not section.IsDone():
        raise ValueError("Section failed")
    wires = b.TopExp_Explorer(section.Shape(), TopAbs_WIRE)
    result=[]
    while wires.More():
        wire=b.static(b.TopoDS,'Wire',wires.Current())
        edges=BRepTools_WireExplorer(wire)
        pts=[]
        while edges.More():
            edge=edges.Current()
            crv=BRepAdaptor_Curve(edge)
            segs=1 if crv.GetType()==GeomAbs_Line else 60
            t0,t1=crv.FirstParameter(),crv.LastParameter()
            if edge.Orientation()==b.TopAbs_REVERSED:
                t0,t1=t1,t0
            for t in np.linspace(t0,t1,segs,endpoint=False):
                v=crv.Value(t)
                pts.append([round(v.X(),3),round(v.Z()-Z,3)])
            edges.Next()
        result.append(pts)
        wires.Next()
    return result


def wiring():
    return dict(out=corner("rear").samples().round(5).tolist(),
                inlet=rear_fork().samples().round(5).tolist(),
                front=fixed("front").samples().round(5).tolist(),
                j31=to_board(1).samples().round(5).tolist(),
                j32=to_board(2).samples().round(5).tolist(),
                length=LOOP, jacket=JACKET)


def render_html(name, data, library=""):
    template=(HERE/(name+".in.html")).read_text(encoding='utf8')
    html=template.replace("/*DATA*/",json.dumps(data,ensure_ascii=False,separators=(',',':')))
    html=html.replace("/*THREE*/",library)
    (HERE/(name+".html")).write_text(html,encoding='utf8',newline="\n")


def diagram(p):
    cuts = {k:section(p[k]) for k in ("42","155","156","157","158","159","160","161","162","163")}
    cuts["42"]=[wire for wire in cuts["42"] if max(z for _,z in wire)>-16]
    render_html("section",dict(cuts=cuts, wire=wiring()))


def three(p, labels):
    lib=c.HW/'scripts/viewer_lib'
    threejs=('/*\n'+(lib/'three-LICENSE.txt').read_text(encoding='utf8')+
             '\n*/\n'+(lib/'three.min.js').read_text(encoding='utf8'))
    data = []
    rear_clip = c.box(-187,0,215,120,65,120)
    front_clip = c.move(c.box(77,0,235,115,70,120),rot_x=45,pivot=(0,0,Z))
    def add(k, name, shape, style_key):
        data.append(dict(id=k, name=name, color="#"+COL[style_key], **b.mesh(shape)))
        if k in ('155','156','159','160','161','T155','T156','T146','148','149','150'):
            volume=front_clip if k in ('T146','148','149','150') else rear_clip
            cut=b.BRepAlgoAPI_Common(shape,volume)
            if not cut.IsDone():
                raise ValueError("Section failed for "+k)
            data.append(dict(id='S'+k,name=name,color="#"+COL[style_key],**b.mesh(cut.Shape())))

    for k in map(str,(*range(146,151),*range(155,168))):
        add(k,labels[k],p[k],style(k))
    for file in ('rear','fixed'):
        for name,g in c.leaves(HERE/(file+'_trial.step')):
            key = name.split(' ')[0]
            if key in ('146','155','156','42','B97','B108'):
                add('T'+key,name,g,style(key))
            if key in ('01','03','04','05'):
                add('W'+key,name,g,{'01':'wire','03':'wire','04':'plus','05':'minus'}[key])
            if name.startswith("前 · 至"):
                add("WF", name,g,'wire')
            if key.startswith('B') and key[1:].isnumeric() and 76<=int(key[1:])<=81:
                add(key,name,g,style(key))
    add("WT","拧紧前的临时走线",fixed("front",5).solid(),"wire")
    render_html("inspect",dict(wire=wiring(), parts=data), threejs)


if __name__=="__main__":
    audit=json.loads((HERE/"check.json").read_text(encoding="utf8"))
    if digest(STEP)!=audit["inputs"][STEP.name]:
        raise ValueError("Rebuild check.py first")
    originals, names=sources()
    diagram(originals)
    three(originals,names)
