"""Revolved parts. The head seating plane is station 0, measured in mm."""
from .native import pair


def diam(s, axis, edge, pos, name, value, vertical):
    s.select(axis,edge)
    view = (s.doc.AddHorizontalDimension2 if vertical else
            s.doc.AddVerticalDimension2)(*s.place(*pos))
    if view is None:
        raise RuntimeError(name)
    view.Diametric = True
    d = view.GetDimension2(0)
    d.Name = name
    if d.DrivenState != 2 or abs(1000*d.SystemValue-value)>1.e-5:
        raise RuntimeError((name,d.SystemValue))
    s.doc.ClearSelection2(True)


def stepped_shank(p, diameter, length, head, thickness, pin=False):
    """A single revolved step. Fasteners point along +X, the pin points down."""
    s = p.profile("Y" if pin else "Z","销头与销杆" if pin else "螺钉头与杆")
    def pt(r,t):
        return (r,t) if pin else (t,r)
    pts = [pt(0,-thickness),pt(head/2,-thickness),pt(head/2,0),pt(diameter/2,0),
           pt(diameter/2,length),pt(0,length)]
    edges = [s.line(a,b) for a,b in zip(pts,pts[1:]+pts[:1])]
    axis = s.line(pts[0],pt(0,-thickness-5),aux=True)
    for i,e in enumerate(edges+[axis]):
        axial = (i%2==1 or i==6)
        s.relation("VERTICAL" if axial==pin else "HORIZONTAL",e)
    s.align(0 if pin else 1,s.ori,edges[0].GetStartPoint2)
    s.align(1 if pin else 0,s.ori,edges[2].GetStartPoint2)
    direction = "v" if pin else "u"
    s.dim(direction,pair(axis),"轴线引出长",pt(-10,-thickness-2.5),5)
    s.dim(direction,pair(edges[1]),"头厚",pt(head/2+4,-thickness/2),thickness)
    s.dim(direction,pair(edges[3]),"头下长度",pt(head/2+7,length/2),length)
    diam(s,axis,edges[1],pt(-9,-8),"头部直径",head,pin)
    diam(s,axis,edges[3],pt(-8,length+5),"销杆直径" if pin else "杆径",diameter,pin)
    return p.revolve(s,"带头销回转" if pin else "螺钉回转外形")


def groove(p):
    """Independent lathe cut, so the groove can be suppressed without editing stock."""
    s = p.profile("Y","挡圈槽刀口")
    q = [(2.4,24.5),(3.6,24.5),(3.6,25.6),(2.4,25.6)]
    lo,out,hi,inside = [s.line(a,b) for a,b in zip(q,q[1:]+q[:1])]
    axis = s.line((0,0),(0,24.5),aux=True)
    s.relation("COINCIDENT",axis.GetStartPoint2,s.ori)
    for e in (axis,out,inside):
        s.relation("VERTICAL",e)
    for e in (hi,lo):
        s.relation("HORIZONTAL",e)
    s.align(1,axis.GetEndPoint2,lo.GetStartPoint2)
    s.dim("v",pair(axis),"槽起点到头下",(-7,12),24.5)
    s.dim("v",pair(inside),"槽宽",(10,25.),1.1)
    diam(s,axis,inside,(-7,31),"槽底直径",4.8,True)
    diam(s,axis,out,(-7,19),"刀口外包径",7.2,True)
    p.revolve(s,"挡圈环槽",cut=True)

