"""Continuous lead sketches in the chassis coordinate system.

Each ordinary lead corresponds to a connected set of gauge bodies in the STEP.
The rear harness uses a common gauge through the swivel (three independent parts).
"""
import math
from types import SimpleNamespace

import numpy as np

from ...routes import LEAD,JACKET,rear_fork,loop
from ..arm import seat_path
from ..harness import PORT,routes
from ..reserve import parked

NAMES={"front":"前","rear":"后","left":"左","right":"右"}
COLORS={"front":"#D98327","rear":"#D44733","left":"#7D54B2","right":"#07887B"}


def singles():
    for side,port in PORT.items():
        for pin in (1,2):
            yield f"J{port}-{pin}",side,pin


def reverse(seg):
    if len(seg)==2:
        return seg[1],seg[0]
    o,x,y,a = seg
    c,s = math.cos(a),math.sin(a)
    return o,x*c+y*s,x*s-y*c,a


def append(segs, new):
    """Remove artificial part boundaries along a straight or a common circle."""
    if segs:
        tail = segs[-1]
        if len(tail)==len(new)==2:
            a,b = tail
            q,r = new
            if abs(math.dist(a,b)+math.dist(q,r)-math.dist(a,r))<1.e-7:
                segs[-1] = a,r
                return
        elif len(tail)==len(new)==4:
            o,x,y,a = tail
            q,u,v,b = new
            if math.dist(o,q)<1.e-7 and np.dot(np.cross(x,y),np.cross(u,v))>0:
                segs[-1] = o,x,y,a+b
                return
    segs.append(new)


def path(key):
    if key=="J3-OUT":
        return seat_path("rear"),JACKET
    if key=="J3-IN":
        return rear_fork(),JACKET
    if key=="J3-U":
        return loop(0),JACKET
    reserve = key.endswith("-S")
    k = key.removesuffix("-S")
    _,side,pin = next(t for t in singles() if t[0]==k)
    parts = routes(side,pin)
    if reserve:
        parts["cabin"] = parked(side,pin)
    segments = []
    for name,route in parts.items():
        entries = route.segments
        if name=="tail":
            entries = [reverse(seg) for seg in reversed(entries)]
        for seg in entries:
            append(segments,seg)
    total = sum(r.length for r in parts.values())
    return SimpleNamespace(segments=segments,length=total),LEAD


def specs():
    from .catalog import PartInfo,WIRES,LONG
    target = "线径@01 线束圆截面扫描"
    rows = []
    for tag,side,pin in singles():
        for extra in (False,True):
            key = tag+("-S" if extra else "")
            desc = "舱内引线" if side=="rear" else "整根引线"
            if extra:
                desc += "_余量20"
            rows.append(PartInfo(key,NAMES[side]+desc,LONG if extra else WIRES,
                      0 if extra else 1,"三维路径参考。双击扫描改线径，编辑路径改弯曲半径。"
                      +("替代普通线，舱内额外保留 20 mm。" if extra else
                        "J5 使用右侧局部坐标，变换见装配位置表。" if side=="right" else "端点以整车坐标表示。"),
                      COLORS[side] if pin==1 else "#34465B",target,.02))
    for key,name in [("J3-OUT","后摆头出线段"),("J3-U","后座活动U弯"),("J3-IN","后叉回线段")]:
        rows.append(PartInfo(key,name,WIRES,1,"后部双线共用包络，按零偏航姿态。不是单根线径或下料长度。",
                             "#CB673D",target,.02))
    return rows


def build(p,key):
    from .paths import path_3d
    route,rad = path(key)
    if key=="J3-U":
        f = swing_path(p,route)
    elif key=="J3-OUT":
        from .mechanical import rear_path
        f = rear_path(p)
    elif key=="J3-IN":
        f = fork_path(p)
    else:
        # J5 uses the same outward X and 180 degree roll as the right dock.
        # This avoids a singular annotation plane on the incoming 3D bend.
        transform = (lambda v:(v[1],v[0],295-v[2])) if key.startswith("J5") else (lambda v:v)
        f = path_3d(p,route,transform,"路径_线束相切圆弧")
    p.sweep(f,2*rad,"线束圆截面扫描",dim="线径")
    p.props({"基准路径长_mm":f"{route.length:.4f}",
             "参考类型":"活动双线包络" if rad==JACKET else "单根绝缘段","坐标":"局部坐标见装配索引" if rad==JACKET or key.startswith("J5") else "整车 XYZ"})


def swing_path(p,route):
    """Vertical plane through the two lips; local X follows the projected chord."""
    from .native import Sketch, pair
    s = Sketch(p,"Y","路径_活动U弯")
    a,b = route.start,route.end
    r = float(route.radii[0])
    h = float(a[2]-route.segments[0][1][2])
    end = float(a[2]-b[2])
    q = s.line((0,0),(0,h))
    cap = s.arc((0,h),(r,h+r),(2*r,h))
    t = s.line((2*r,h),(2*r,end))
    for line in [q,t]:
        s.relation("VERTICAL",line)
        s.relation("TANGENT",line,cap)
    s.relation("COINCIDENT",q.GetStartPoint2,s.ori)
    s.dim("v",pair(q),"摆头侧垂长",(-6,h/2),h)
    s.dim("v",(s.ori,t.GetEndPoint2),"两端高差",(2*r+6,end/2),end)
    s.dim("r",(cap,),"回环半径",(r+3,h+r+6),r)
    return s.done()


def fork_path(p):
    from .native import Sketch
    s = Sketch(p,"Y","路径_穿叉回线")
    l1 = s.line((4,0),(7,0))
    a = s.arc((7,0),(7+9/math.sqrt(2),9-9/math.sqrt(2)),(16,9))
    l2 = s.line((16,9),(16,16))
    s.relation("HORIZONTAL",l1)
    s.relation("VERTICAL",l2)
    s.relation("TANGENT",l1,a)
    s.relation("TANGENT",a,l2)
    s.coord(l1.GetStartPoint2,4,0,("进线位置","进线高度"))
    s.dim("u",(s.ori,l2.GetStartPoint2),"出口横距",(9,-10),16)
    s.dim("v",(s.ori,l2.GetEndPoint2),"引出高度",(-5,9),16)
    s.dim("r",(a,),"折弯半径",(19,3),9)
    return s.done()

