"""Native split dock parts. Coordinates are referenced to mating faces or pivot.

The side pair uses one part, installed with a half-turn about its local X axis
on the right. No global offsets to the vehicle are embedded in solid stock.
"""
import math

from .native import pair, Sketch
from ..arm import (BOSS, FIT, M3_AT, PLATE, ROOT, SPLIT, arm_path, seat_path,
                   M4_RELIEF_D, arm_relief_depth, m4_bearing,
                   POCKET_DIAMETER, POCKET_OFFSET, POCKET_DEPTH)
from ...routes import CHANNEL, EXIT, GUIDE, TOOTH_HALF


def flange(p):
    p.slab(0,7,21,12,"车架安装法兰",size="法兰厚度")
    p.slab(7,13,10.5,12,"加厚根肩",size="肩长")
    p.holes(-.5,8,14.5,6,4.3,"四孔安装组")


def fork(p):
    """X0 on the chassis. Machine the central clevis gap from a single round lug."""
    flange(p)
    s = p.profile("Z","连杆与圆头叉耳")
    lower = s.line((13,-10),(38,-10))
    cap = s.arc((38,-10),(48,0),(38,10))
    upper = s.line((38,10),(13,10))
    root = s.line((13,10),(13,-10))
    for e in [lower,upper]:
        s.relation("HORIZONTAL",e)
        s.relation("TANGENT",e,cap)
    s.relation("VERTICAL",root)
    center = cap.GetCenterPoint2
    s.align(1,s.ori,center)
    s.dim("u",(s.ori,center),"铰点到法兰",(19,-18),38)
    s.dim("u",(s.ori,root.GetStartPoint2),"肩端位置",(6.5,15),13)
    s.dim("r",(cap,),"耳端半径",(49,13),10)
    p.solid(s,-12,12,"圆头双耳毛坯",size="双耳总高")
    # The two residual 1 mm rails at the fork root act as yaw stops.
    gap = [(24,-9),(31,-9),(31,-12),(50,-12),(50,12),(31,12),(31,9),(24,9)]
    p.poly("Z",-6.8,6.8,gap,"叉口与限位肩",cut=True,size="叉口净高",
           names={(0,1):"叉口起点",(0,2):"限位末端",(0,3):"开口外延"})
    p.round("Z",-13,13,6.3,"上下耳共轴销孔",a=38,cut=True)
    p.round("Z",-16,-10.5,2*GUIDE,"出线管脚",a=16)
    p.round("X",-.5,24.5,6.4,"车架侧引线孔",cut=True)
    s = Sketch(p,"Y","路径_后叉下引弯道")
    # On the top datum +v points down. Radius and both tangencies are driving.
    l1 = s.line((4,0),(7,0))
    a = s.arc((7,0),(7+9/math.sqrt(2),9-9/math.sqrt(2)),(16,9))
    l2 = s.line((16,9),(16,17))
    s.relation("HORIZONTAL",l1)
    s.relation("VERTICAL",l2)
    s.relation("TANGENT",l1,a)
    s.relation("TANGENT",a,l2)
    s.coord(l1.GetStartPoint2,4,0,("入口位置","入口高度"))
    s.dim("u",(s.ori,l2.GetStartPoint2),"管脚中心距",(9,-10),16)
    s.dim("v",(s.ori,l2.GetEndPoint2),"下引终点",(-5,9),17)
    s.dim("r",(a,),"下弯半径",(19,3),9)
    p.sweep(s.done(),2*CHANNEL,"下引弧形线孔",cut=True)


def sleeve(p, bore=6.1):
    p.round("Z",-6.5,6.5,7.9,"衬套同心环",bore=bore,size="套长")


def pin(p):
    """Z0 at the head bearing face; the groove remains a separate machining step."""
    from .turning import groove, stepped_shank
    stepped_shank(p,6.,26.2,9.4,1.4,pin=True)
    groove(p)


def corner_plate(p, face, thickness, label):
    d, c = 20.25, 18.45
    p.poly("X",face-thickness,face,[(-d,-c),(-c,-d),(c,-d),(d,-c),
           (d,c),(c,d),(-c,d),(-d,c)],label, size="板厚",
           names={(0,1):"直边高度",(0,2):"板高",(1,1):"板宽",(1,2):"直边宽度"})


def locator(p, face, *, socket):
    clearance = FIT if socket else 0.
    a, b = 6+clearance, 5.4+clearance
    trim = 2.6+clearance*(2-math.sqrt(2))
    p.poly("X", face-BOSS-clearance,face+.15 if socket else face,
           [(-a,-b),(a,-b),(a,b-trim),(a-trim,b),(-a,b)],
           "防呆定位凹口" if socket else "防呆定位凸台",cut=socket,
           names={(0,1):"止口高度",(1,1):"止口宽度",(0,2):"削角高度位置",(1,2):"削角横向位置"})


def face_cuts(p, face, *, rear):
    locator(p,face,socket=True)
    p.round("X",face-arm_relief_depth(rear),face+.2,M4_RELIEF_D,"磁铁螺钉头避空",cut=True)
    p.holes(face-PLATE-1,face+1,M3_AT,M3_AT,3.5,"分体螺钉双通孔",True)


def bend_points(seg, start):
    """Use the actual midpoint of the analytic arc, never a chord interpolation."""
    o, x, y, angle = seg
    def point(a):
        m = o+x*math.cos(a)+y*math.sin(a)
        return (float(m[0]-start),float(m[1]*math.sqrt(2)))
    return point(0), point(.5*angle), point(angle)


def endpoint(arc, pos):
    return min(pair(arc), key=lambda pt: math.dist((1000*pt.X,1000*pt.Y),pos))


def arm_guide(p, origin):
    """Double-tangent S. One sketch controls the reinforcing rib and the cable lumen."""
    p.tilted()
    s = Sketch(p,"D","路径_双圆弧相切过渡")
    route = arm_path("front")
    head = bend_points(route.segments[0],origin)
    tail = bend_points(route.segments[2],origin)
    a = s.arc(*head)
    mid = s.line(head[-1],tail[0])
    b = s.arc(*tail)
    s.relation("TANGENT",a,mid)
    s.relation("TANGENT",mid,b)
    start = endpoint(a,head[0])
    end = endpoint(b,tail[-1])
    s.align(0,start,a.GetCenterPoint2)
    s.align(0,end,b.GetCenterPoint2)
    s.coord(start,SPLIT-origin,23.5,("分型面位置","出线半径"),9)
    s.coord(end,ROOT-origin,0.,("入口轴向位置","入口偏高"),4)
    s.dim("r",(a,),"分体端弯曲半径",(head[0][0]+3,26),5.5)
    s.dim("r",(b,),"根部弯曲半径",(tail[-1][0]-9,9),12)
    return s.done()


def fixed_arm(p, front):
    base = 90. if front else 77.
    face = SPLIT-base
    span = 24.8 if front else 21.
    flange(p)
    p.slab(13,42 if front else 55,10,11,"中空梁主体",size="直梁长")
    p.slab(132-base,face,11,11,"四面过渡肩",slope=(span-11)/8)
    corner_plate(p,face,PLATE,"分体连接板")
    path = arm_guide(p,base)
    p.sweep(path,8.1,"弯管外壁加强")
    p.round("X",-.5,ROOT-base,8,"车架进线沉孔",cut=True)
    p.sweep(path,2*CHANNEL,"连杆内部线道",cut=True)
    face_cuts(p,face,rear=False)


def rear_arm(p):
    """Origin at the yaw pivot. Ear relief is cut before the central 13 mm web."""
    face = SPLIT-128
    corner_plate(p,face,PLATE,"摆臂连接板")
    for sgn,lo,hi in [("上",6.5,23.5),("下",-23.5,-6.5)]:
        p.round("Z",lo,hi,21.4,sgn+"叉耳摆动避让",cut=True)
    p.rect("X",-3,13,12.5,-30,30,-12.5,"后端弯管避让",cut=True)
    p.rect("X",0,face,-8,-6.5,8,6.5,"铰接腹板")
    p.round("Z",-6.5,6.5,18.4,"摆轴圆台")
    p.rect("X",-12.2,-8,-TOOTH_HALF,-6.5,TOOTH_HALF,6.5,"转角限位齿",
           labels=("限位齿宽","齿高"))
    p.round("Z",-7,7,8.,"可换衬套座孔",cut=True)
    p.round("X",0,4.2,7.5,"内侧工艺退刀孔",cut=True)
    face_cuts(p,face,rear=True)


def rear_path(p):
    from .paths import path_3d
    def local(v):
        return -v[0]-SPLIT, -v[1], v[2]-295
    return path_3d(p,seat_path("rear"),local,"路径_磁座转向与下引",guide=True)


def seat_elbow(p):
    s = Sketch(p,"D","路径_磁铁出线圆弧")
    lead = s.line((5.5,17),(5.5,18))
    arc = s.arc((5.5,18),(5.5/math.sqrt(2),18+5.5/math.sqrt(2)),(0,23.5))
    s.relation("VERTICAL",lead)
    s.relation("TANGENT",lead,arc)
    s.align(0,arc.GetCenterPoint2,endpoint(arc,(0,23.5)))
    # Centre on the split plane. Changing radius moves the outlet along X.
    s.align(0,s.ori,arc.GetCenterPoint2)
    s.dim("v",(s.ori,lead.GetStartPoint2),"线根位置",(-6,8.5),17.)
    s.dim("v",pair(lead),"引出直段",(10,17.5),1.)
    s.dim("r",(arc,),"出线弯曲半径",(8.5,26),5.5)
    return s.done()


def load_slot(p, rear):
    """Slot with two different floor depths. The crown is a cylindrical cut."""
    r = 25. if rear else 23.5
    tangent = -1. if rear else 0.
    cap = r/math.sqrt(2)
    p.round("X",tangent,23.5,2*CHANNEL,"装线槽圆顶",a=cap,b=-cap,cut=True)
    if p.diagonal is None:
        p.tilted()
    pts = [(tangent,r-CHANNEL),(2.5,r-CHANNEL),(2.5,15.),(23.5,15.),
           (23.5,r),(tangent,r)]
    p.poly("D",-CHANNEL,CHANNEL,pts,"装线槽阶梯底",cut=True,size="槽净宽",
           names={(1,1):"内端半径",(1,2):"留唇半径",(1,3):"圆顶轴距"})


def holder(p, side):
    """X0 is the parting face for all three seats. Local X follows the magnet."""
    rear, front = side=="rear", side=="front"
    if rear:
        path = rear_path(p)
        p.sweep(path,2*GUIDE,"后引弯管加强")
        p.slab(1.1,15.,32.,36.,"管壁前端修齐",cut=True)
        corner_plate(p,.9,.9,"连接背板")
        p.slab(.5,4.1,22.6,22.6,"公锥座底")
        p.slab(4.1,20.1,22.6,22.6,"四面公锥",slope=-3.6/16)
    else:
        d = 24.8 if front else 21.
        slope = (d-11)/8
        root = d-.5*slope
        p.slab(0.,.5,root,root,"分体过渡斜肩",slope=slope)
        if front:
            p.slab(.5,35.5,24.8,24.8,"前磁座外框")
            p.slab(20.4,35.9,19.4,19.4,"四面母锥口",slope=3.5/15.5,cut=True)
        else:
            p.slab(.5,20.1,21,24,"侧磁座方壳")
            rail_pair(p)
    locator(p,0.,socket=False)
    p.round("X",POCKET_OFFSET,POCKET_OFFSET+POCKET_DEPTH,POCKET_DIAMETER,
            "磁铁安装腔",cut=True,dim="磁铁配合径")
    step = m4_bearing(rear)-SPLIT
    p.round("X",-5.5,step,M4_RELIEF_D,"背锁头部沉孔",cut=True)
    p.round("X",step-.05,3.5,4.4,"磁铁背锁通孔",cut=True)
    p.holes(-.5,5.65,M3_AT,M3_AT,4.5,"热熔嵌件双盲孔",True)
    if not rear:
        p.tilted()
        path = seat_elbow(p)
    p.sweep(path,2*CHANNEL,"磁铁根部引线孔",cut=True)
    load_slot(p,rear)


def rail_pair(p):
    """The two mating V sections, tapered entries and anti-shear key are separate."""
    top, low = 20.5,-20.5
    p.poly("Y",-21.,21.,[(20.1,top-2.4),(23.5,top-.6),(23.5,top+.6),(20.1,top+2.4)],
           "上侧公形导轨",size="导轨全宽")
    edges = [[(20.1,21*s),(24.3,13*s),(24.3,22*s)] for s in (-1,1)]
    p.loops("Z",top-4,top+4,edges,"公轨两端倒斜",cut=True)
    p.poly("Z",top-.55,top+.55,[(23.4,-3.5),(24.3,-1.5),(24.3,1.5),(23.4,3.5)],
           "公轨止滑凸齿",size="齿厚")
    p.poly("Y",-22,22,[(20.7,low-2.65),(20.1,low-2.45),(17.1,low-.65),
            (17.1,low+.65),(20.1,low+2.45),(20.7,low+2.65)],"下侧母形导槽",cut=True)
    corners = [[(a*13,low+b*2.45),(a*22,low+b*3.60),(a*22,low+b*2.)]
               for a in (-1,1) for b in (-1,1)]
    p.loops("X",17.,21.2,corners,"母槽四角导入",cut=True)
    p.poly("Z",low-.95,low+.95,[(17.2,-4),(15.9,-1.7),(15.9,1.7),(17.2,4)],
           "母槽止滑齿窝",cut=True,size="窝高")

