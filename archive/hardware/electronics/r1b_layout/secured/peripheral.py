"""Edge-clamped PD, CAN board cradle and removable IMU pocket. Units are mm.

The small fasteners are geometric envelopes. Tapped holes show the nominal screw
diameter, not the pilot drill. Use insulating pads at PCB contacts. Test the
actual boards and the clamp preload before any release.
"""
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.gp import gp_Ax2,gp_Pnt,gp_Dir
from archive.hardware.r1b_fit import core as c

b=c.b
RING='MF-022 / 15 mm integral rim'
X,Y=b.X,b.Y


def cone(base,axis,r0,r1,h):
    return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(*base),gp_Dir(*axis)),r0,r1,h).Shape()


def fasten(new,cuts,host,stock,label,base,axis,diameter,length):
    # 90 degree flat head with mating countersink in the host panel.
    r=diameter/2
    pos=lambda d: tuple(a+d*b for a,b in zip(base,axis))
    screw=c.fuse(c.cyl(pos(.09),axis,r,length),cone(pos(.09),axis,2*r,r,r))
    new[label]=screw
    cuts.setdefault(host,[]).extend([
        c.cyl(pos(-.05),axis,r+.15,length+.1),
        cone(pos(-.05),axis,2*r+.14,r, r+.14)])
    return c.cut(stock,c.cyl(base,axis,r,length+.4))


def can(new,cuts):
    # Fit the lower and upper halves onto the board before fixing to L02.
    for x in (-24,18):
        cuts[f'CAN saddle {x}']=None
    for side in ('bottom','top'):
        is_low=side=='bottom'
        def tab(x,y,z,w,t,h):
            return c.box(x,y,z if is_low else 574-z-h,w,t,h)
        x_min=-32 if is_low else -17
        stock=tab(x_min,-35,274.8,34-x_min,5,2)
        stock=c.fuse(stock,tab(32.25,-32.4,276,1.75,2.4,3.35))
        if is_low:
            stock=c.fuse(stock,tab(-32,-32.3,276,1.75,2.3,9))
        for x in (-12.5,19):
            stock=c.fuse(stock,tab(x-3,-49,275,6,16.2,8),
                tab(x-3,-32.8,275,6,2.8,1.8),
                tab(x-3,-30.85,275,6,.85,4.5))
            new[f'CAN back liner {side} {x}']=tab(x-3,-32.8,277,6,.2,4)
            new[f'CAN face liner {side} {x}']=tab(x-3,-31,277,6,.15,2.5)
            stock=fasten(new,cuts,'L02',stock,f'CAN M2.5x12 {side} {x}',
                         (x,-55,279 if is_low else 295),Y,2.5,12)
        new[f'CAN cradle {side}']=stock


def pd(new,cuts):
    for z in (239.25,275.25):
        cuts[f'PD rail {z}']=None
    low=c.fuse(c.box(-87.2,-52.2,235,3.2,59.4,8.5),
               c.box(-84,-52.2,235,7.1,59.4,2.05))
    for y in (-54.2,7.2):
        low=c.fuse(low,c.box(-86,y,235,7,2,6))
    # Relieve the motor crown (M2C, excluded from the electronics STEP).
    low=c.cut(low,c.box(-90,-14,230,20,30,7.25))
    for y in (-43,-23):
        low=c.fuse(low,c.box(-78.15,y,236,1.25,8,4))
        new[f'PD lower liner {y}']=c.box(-78.4,y,237.25,.25,8,2.75)
    for y in (-45,-7):
        low=fasten(new,cuts,RING,low,f'PD M2x5 lower {y}',(-90,y,241),X,2,5)
    new['PD lower cradle']=low
    high=c.box(-87.2,-49,275.25,3.2,53,7)
    for y in (-19,-5):
        high=c.fuse(high,c.box(-84,y,281.45,7.1,7,.8),
                    c.box(-78.15,y,278.5,1.25,7,3.75))
        new[f'PD upper liner {y}']=c.box(-78.4,y,278.5,.25,7,2.75)
    for y,z in ((-45,279.25),(-9,280.8)):
        high=fasten(new,cuts,RING,high,f'PD M2x5 upper {y}',(-90,y,z),X,2,5)
    new['PD upper keeper']=high


def imu(new,cuts):
    cuts['IMU shoe']=None
    floor=c.box(44.75,-12.5,289.65,15.5,25,1.35)
    lips=[c.box(x,-12.5,291,1.5,25,8.7) for x in (44.75,58.75)]
    ears=[]
    for y in (-1,1):
        ears.extend([c.box(44.75, -13 if y<0 else 11.25,291,15.5,1.75,8.7),
                     c.box(49,-17.6 if y<0 else 11.25,296.4,7,6.35,5.6)])
    stock=c.fuse(floor,*lips,*ears)
    stock=c.cut(stock,c.box(44,-4,294,3,8,8))
    for y in (-14.5,14.5):
        stock=fasten(new,cuts,RING,stock,f'IMU M2.5x10 {y}',
                     (52.5,y,308),(0,0,-1),2.5,10)
    new['IMU pocket']=stock
    new['IMU isolating pad']=c.box(46.5,-11,300,12,22,2)


def design(items):
    new,cuts={},{}
    can(new,cuts)
    pd(new,cuts)
    imu(new,cuts)
    return new,cuts
