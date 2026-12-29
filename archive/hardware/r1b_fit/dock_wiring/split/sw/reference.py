"""Interface references from the trial, including the M6 insert and battery pockets.

The chassis part uses Z0 at the four magnet axes, i.e. Z=295 in the vehicle.
Electrical shapes are layout references, not fabrication drawings.
"""
from __future__ import annotations

import math

from .native import pair, uv


def rectangle(x0,y0,x1,y1):
    return [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]


def equal_holes(p, axis, start,end,points,diameter,name):
    """Shared drill diameter and explicitly aligned rows, including irregular patterns."""
    sk = p.profile(axis,name)
    first = None
    groups = [{},{}]
    coords = [uv(axis,*pt) for pt in points]
    xmin, ymin = [min(0.,min(q[i] for q in coords)) for i in (0,1)]
    for i,(u,v) in enumerate(coords):
        q = sk.circle((u,v),diameter,"孔径",position=False,same=first)
        if first is None:
            first = q
        node = q.GetCenterPoint2
        for j,val in enumerate((u,v)):
            k = round(val,7)
            if k in groups[j]:
                sk.align(j,groups[j][k],node)
            else:
                groups[j][k] = node
                n = len(groups[j])
                label = ("列","行")[j]+f"{n:02d}"
                pos = (xmin-3-4*n,v/2) if j else (u/2,ymin-3-4*n)
                sk.linear(j,sk.ori,node,label,k,pos)
    p.solid(sk,start,end,name,cut=True)


def frame(p):
    # Start at the closed top rim so that the four thinner walls stay connected.
    def decks(z0,z1,rects,name,cut=False):
        p.loops("Z",z0-295,z1-295,[rectangle(*r) for r in rects],name,cut=cut)
    decks(300,308,[(-90,-77,90,77),(-80,-67,84.5,67)],"顶沿闭合环梁")
    profile = [(-90,231),(-82,224),(-51,224),(-34,239),(34,239),
               (51,224),(60,215),(90,215),(90,308),(-90,308)]
    for lo,side in [(-77,"左"),(73.5,"右")]:
        p.poly("Y",lo,lo+3.5,[(x,z-295) for x,z in profile],side+"承载侧壁",size="壁厚")
    p.rect("X",87,90,-77,-80,77,13,"前承载端壁",size="壁厚")
    p.rect("X",-90,-87.2,-77,-64,77,13,"后承载端壁",size="壁厚")
    decks(302,308,[(-56,-77,-49,77),(49,-77,56,77)],"前后定位跨梁")
    decks(284.5,308,[(-22,-77,22,-55.05),(-22,55.05,22,77)],"侧磁座抗扭桥")
    decks(282.5,308,[(84.5,-22,90,22),(-90,-22,-80,22)],"前后磁座锚台")
    decks(284.5,308,[(a,y,b,y+6) for a,b in [(56,87),(-87.2,-56)] for y in (-45,39)],"四道纵肋")
    decks(215,300,[(61.2,-52,87,-49),(61.2,49,87,52)],"抽屉两侧腹板")
    rails = [(61.2,-49,87,-44.2),(61.2,44.2,87,49)]
    decks(215,219.3,rails,"抽屉下导轨")
    decks(222.7,226,rails,"抽屉上导轨")
    p.rect("X",86.5,90.5,-44.5,-76,44.5,-26.2,"前电池抽屉开口",cut=True)
    p.rect("X",86.5,90.5,-48.6,-75.7,48.6,-72.3,"滑轨舌片通槽",cut=True)
    p.rect("X",-90.5,-87,-22,-64,22,-57,"后壁过线豁口",cut=True)
    vents = [rectangle(-29,z-295,29,z-295+2.6) for z in (248,255,262,269,276)]
    p.loops("X",-90.5,-87,vents,"后壁通风格栅",cut=True)
    for x,y,d,z0,n in [(52.5,40,4.2,6.5,"跨梁顶孔"),(82,70,4.4,4.5,"四角顶孔")]:
        s = p.profile("Z",n)
        s.grid(x,y,d)
        p.solid(s,z0,13.5,n,cut=True)
    for name,axis,base,sign in [("前","X",90,1),("后","X",-90,-1),
                                ("左","Y",-77,-1),("右","Y",77,1)]:
        for lo,hi,diam,kind in [(-10.5,1.,4.3,"连接孔"),(-5.6,-1.2,5.6,"嵌件沉孔")]:
            n = name+"法兰"+kind
            s = p.profile(axis,n)
            s.grid(14.5,6,diam)
            a,b = sorted((base+sign*lo,base+sign*hi))
            p.solid(s,a,b,n,cut=True)
        a,b = sorted((base-sign*23,base+sign))
        p.round(axis,a,b,8.5,name+"向过线口",cut=True)
    decks(282.5,296,[(-4.5,59,4.5,68),(-4.5,-68,4.5,-59)],"侧磁座下穿线槽",True)
    decks(235,247,[(81,y-6,87,y+6) for y in (-60,60)],"抽屉防转螺母座")
    half = 2.95
    r = 2*half/math.sqrt(3)
    pockets = [[(y+dy,-54+dz) for dy,dz in [(-half,7),(-half,-r/2),(0,-r),(half,-r/2),(half,7)]]
               for y in (-60,60)]
    p.loops("X",82.7,87,pockets,"防转螺母上开口",cut=True)
    equal_holes(p,"X",80,99,[(-60,-54),(60,-54)],3.8,"抽屉双锁孔")


def pcb_outline(p):
    """Board perimeter with 12 genuine tangent quadrants on a stepped outline."""
    contour = [(-45,-28,2),(45,-28,2),(45,-20,1.5),(6.5,-20,1.5),
               (6.5,12.5,1.5),(45,12.5,1.5),(45,28,2),(-20,28,2),
               (-20,23,1.5),(-31,23,2),(-31,8.5,1.5),(-45,8.5,2)]
    s = p.profile("Y","板框相切圆角")
    pts = [(x,-z) for x,z,r in contour]
    def offset(a,b,r):
        length = math.dist(a,b)
        return tuple((y-x)*r/length for x,y in zip(a,b))
    def shift(pt,d,e=(0.,0.),k=1.):
        return tuple(x+k*(y+z) for x,y,z in zip(pt,d,e))
    before,after,arcs = [],[],[]
    for i,pt in enumerate(pts):
        r = contour[i][-1]
        a = offset(pt,pts[i-1],r)
        b = offset(pt,pts[(i+1)%len(pts)],r)
        before.append(shift(pt,a))
        after.append(shift(pt,b))
        midpoint = shift(pt,a,b,1-1/math.sqrt(2))
        arcs.append(s.arc(before[-1],midpoint,after[-1]))
    lines = [s.line(a,b) for a,b in zip(after,before[1:]+before[:1])]
    axes = [{},{}]
    for i,(pt,edge) in enumerate(zip(pts,lines)):
        a,b = after[i],before[(i+1)%len(pts)]
        j = 0 if a[0]==b[0] else 1
        s.relation("VERTICAL" if j==0 else "HORIZONTAL",edge)
        s.relation("TANGENT",arcs[i],edge)
        s.relation("TANGENT",edge,arcs[(i+1)%len(pts)])
        coord = pt[j]
        ref = edge.GetStartPoint2
        if coord in axes[j]:
            s.align(j,axes[j][coord],ref)
        else:
            axes[j][coord] = ref
            n = len(axes[j])
            pos = (coord/2,-30-4*n) if not j else (-47-4*n,coord/2)
            s.linear(j,s.ori,ref,("板边横距","板边纵距")[j]+str(n),coord,pos)
    first = {}
    for i,a in enumerate(arcs):
        r = contour[i][2]
        if r in first:
            s.relation("SAMELENGTH",first[r],a)
        else:
            first[r] = a
            x,y = pts[i]
            s.dim("r",(a,),"外圆角半径" if r==2 else "过渡圆角半径",(x+math.copysign(6,x),y+4),r)
    p.solid(s,-.5,.5,"板框与圆角",size="板厚")


def repeat_x(p,seed,n,pitch,name):
    p.doc.ClearSelection2(True)
    p.plane("X",False,1)
    assert seed.Select2(True,4)
    f = p.fm.FeatureLinearPattern5(n,pitch/1000,1,0.,False,False,"","",True,False,
                                 False,False,False,False,False,False,False,False,0.,0.,False,False)
    p.add(f,name,{"D1":"列数","D3":"孔列间距"})


def board(p):
    """Rev B outline and all 72 drilled positions. Local (0,0,0) is the box centre."""
    pcb_outline(p)
    def drill(centers,dia,name):
        equal_holes(p,"Y",-1,1,centers,dia,name)
    drill([(x,z) for x in (-16.5,41.5) for z in (-24.5,24.5)],2.7,"板固定孔")
    drill([(-37.4,5.5-9.1*i-3.5*j) for i in range(4) for j in range(2)],1.2,"四路端子焊孔")
    drill([(-31.6,4.5),(-31.6,-.5)],1.8,"电源焊孔")
    drill([(-12.,20.6),(-5.9,22.9),(-.2,22.9),(-6.6,17.85)],.4,"上沿过孔")
    drill([(-11.78,13.34-9.1*i) for i in range(4)]+[(3.675,7.775),(3.675,-1.425)],.30,"信号过孔")
    drill([(x,z-9.1*i) for x,z in [(-14.33,9.1),(-8.4825,7.57)] for i in range(4)],.32,"通道过孔")
    drill([(-11.63,-23.23),(-11.63,-25.77)],1.0,"双排针首列")
    repeat_x(p,p.doc.FeatureByPositionReverse(0),20,2.54,"双排针二十列")


def terminal_screw(p):
    p.round("Y",0,1.3,2.58,"端子螺钉头",size="头厚")
    p.rect("Y",-.1,.4,-.24,-1.5,.24,1.5,"起子槽",cut=True)


def plug(p):
    # Origin at the two contact midpoints on the connector's input face.
    p.rect("X",0,11.6,-5.55,-3.5,5.55,3.5,"插头塑壳")
    equal_holes(p,"X",-.1,4.4,[(.5,t) for t in (-1.75,1.75)],2.14,"两路进线孔")
    equal_holes(p,"Y",-5.65,-3.8,[(5.7,t) for t in (-1.75,1.75)],2.88,"夹紧螺钉沉孔")


def header(p):
    # X0 at mating face, Y0 at board face. Arched lips and taper tips match Rev B.
    p.rect("X",0,9.2,-7.25,-4.2,0,4.2,"双路端子本体")
    p.rect("X",2.9,3.5,-7.55,-4.2,-7.25,4.2,"外侧防呆肋")
    half = [(-6.5,-1.5),(-6.5,1.5),(-5.7,1.25),(-5.7,.75),(-4.8,.75),
            (-4.8,1.5),(-.5,1.5),(-.5,1),(-.5,-1),(-.5,-1.5),(-4.8,-1.5),
            (-4.8,-.75),(-5.7,-.75),(-5.7,-1.25)]
    levels = (-1.75,1.75)
    s = p.profile("X","双拱口与键位")
    s.profiles([[(y,z+c) for y,z in half] for c in levels],
               arcs={(i,7):((-1.1,c),17/15) for i,c in enumerate(levels)})
    p.solid(s,-.1,6.6,"端子插槽",cut=True)
    def pins(axis,a,b,x,d,label,taper=0.):
        p.loops(axis,a,b,[rectangle(x-d,c-d,x+d,c+d) for c in levels],label,slope=taper)
    pins("X",2.,6.65,-3.,.425,"插合触针")
    pins("X",1.4,2.,-3.,.225,"触针尖锥",1/3)
    pins("Y",0,2.8,8.,.425,"焊接引脚")
    pins("Y",2.8,3.4,8.,.425,"引脚导入锥",-1/3)


def specs():
    from .catalog import PartInfo,REF
    args = [
        ("REF-M6","新版上框与安装位",1,"原点位于四路磁铁轴线交点，车体高度 295。含电池防转螺母座。",
         "#6E8995","孔径@截面_后向过线口",.05),
        ("REF-PCB","MAG4_RevB板框与钻孔",1,"仅用作端子和安装孔位置参考。电路制造以原始板件资料为准。",
         "#23796C","板厚@01 板框与圆角",.05),
        ("REF-HDR","板端双路插座",4,"两孔共用壳体。板面为 Y 零位，包括触针、锥尖及圆弧键位。",
         "#298C70","拉伸长度@01 双路端子本体",.05),
        ("REF-PLG","线端两位插头",4,"以进线端面中心为原点。仅含外形、进线孔及螺钉座。",
         "#417F67","孔径@截面_两路进线孔",.05),
        ("REF-SCR","端子一字螺钉头",8,"模型仅含螺钉头及一字槽。","#A8B9C3","外径@截面_端子螺钉头",.04)]
    return [PartInfo(k,n,REF,q,h,c,t,d) for k,n,q,h,c,t,d in args]


def build(p,key):
    {"REF-M6":frame,"REF-PCB":board,"REF-HDR":header,
     "REF-PLG":plug,"REF-SCR":terminal_screw}[key](p)

