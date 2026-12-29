"""A separate 20 mm storage option for each lead, keeping the rear U unaltered.

The shapes represent prescribed static routing options. There is no elastic
cable solver or unmodelled extension hidden in the lengths.
"""
from __future__ import annotations

import math

import numpy as np

from ...battery.verify import envelope
from ..export import write
from ..geometry import NAMES, b, c, digest, report
from ..routes import LEAD, Route, unit
from .access import load_trial
from .arm import HERE
from .deliver import COL
from .harness import PORT, SAMPLES, SERVICE, cabin
from .verify import OLD_KEYS, clear, require

# Angle of outer arcs, two tilt angles around the original straight, centre offset.
BOW = {"front":(78,(194,175),-8.),"left":(79,(172,180),0.),"right":(80,(180,180),0.)}
DRIVE={"21","23","28","37","38","39","40","41"}


def rear_drop(pin,fraction):
    """A 10 mm longer reach on both sides of the vertical drop adds 20 mm."""
    y,z={1:(.85,262.3),2:(-.85,258.8)}[pin]
    x=-77.+fraction*SERVICE/2
    p=Route((-94,y,295)).line((x,y,295)).bend((x,y,289))
    p.line((x+6,y,z+6)).bend((x,y,z+6)).line((-79,y,z))
    return p.bend((-79,y+6,z)).line((-85,27.6,z))


def parked(side,pin,fraction=1.):
    """Replace the long cabin straight with three tangent arcs (+a, -2a, +a).

    The chord is 4 R sin(a), the arclength 4 R a. Partial poses vary the
    angle at the same chord. Their length changes are nonlinear.
    """
    if not 0<=fraction<=1:
        raise ValueError(fraction)
    if not fraction:
        return cabin(side,pin)
    if side=="rear":
        return rear_drop(pin,fraction)
    path=cabin(side,pin)
    degrees,tilts,phase=BOW[side]
    tilt=math.radians(tilts[pin-1])
    a,b0=path.segments[4]
    length=np.linalg.norm(b0-a)
    t=unit(b0-a)
    z=np.array([0.,0.,1.])
    u=unit(z-t*(t@z))
    n=u*math.cos(tilt)+np.cross(t,u)*math.sin(tilt)
    angle=math.radians(degrees)
    chord=SERVICE*math.sin(angle)/(angle-math.sin(angle))
    room=(length-chord)/2
    require(room>abs(phase),"Bow too long")
    radius=chord/(4*math.sin(angle*fraction))
    theta=degrees*fraction
    bow=Route(a).line(a+(room+phase)*t)
    bow.bend(bow.end+radius*n,theta)
    for delta in (2*theta,theta):
        # Each reversal of curvature reflects the old centre about the joint.
        bow.bend(2*bow.end-bow.segments[-1][0],delta)
    bow.line(b0)
    require(abs(bow.length-length-(4*radius*angle*fraction-chord))<1e-6,"Bow length")
    path.segments[4:5]=bow.segments
    path.length+=bow.length-length
    path.radii.extend(bow.radii)
    return path


def cooling():
    """Keep the original airflow test volumes in r1b_fit/verify.py clear."""
    return {"fan":c.cyl((-.5,49,268.9),b.Y,10.6,6),
            "duct":c.box(-12.5,56,221,16,16.5,59),
            "intake":c.box(-12.5,56,221,16,35,17)}


def adjustment(p,wires):
    """Follow the existing 17-position slide test with the new wires."""
    drive={k:p[k] for k in DRIVE}
    near=[]
    for k,g in drive.items():
        limits=c.bb(g)
        swept=(*limits[:2],limits[2]-4,*limits[3:5],limits[5]+4)
        for label,q in wires.items():
            if c.broad(swept,c.bb(q)) and c.distance(g,q)<4.01:
                near.append((k,label))
    for index in range(-8,9):
        dz=index/2
        models={k:c.move(g,z=dz) for k,g in drive.items()}
        belt=b.belt_loop(lambda u,v:(v,b.WHEEL_PULLEY_Y+1,b.WHEEL_Z+u),
                         b.WHEEL_C+dz,b.pitch_radius(60),b.pitch_radius(20),
                         (0,b.BELT_WIDTH,0))
        clear(belt,wires,f"Belt at {dz}")
        for k,key in near:
            clear(models[k],{key:wires[key]},f"{k} at {dz}")
    return dict(near_pairs=near,step_mm=.5,travel_mm=[-4,4],poses=17)


def check(p,mods,fork,lines):
    original={k:g for k,g in p.items() if k not in OLD_KEYS|SAMPLES}
    keep={k:g for k,g in lines.items() if not k.endswith(".cabin")}
    structures={s+"."+k:q for s,m in mods.items() for k,q in m.items().items()}
    air=cooling()
    static={**original,**keep,**structures,**dict(envelope(allowance=.30)),**air,"155":fork}
    tests=[]
    for fraction in (0.,.25,.5,.75,1.):
        print("Routing state",fraction,flush=True)
        cabins={}
        gaps={}
        gained={}
        for side,j in PORT.items():
            for i in (1,2):
                tag=f"J{j}.{i}"
                ident=tag+".cabin"
                route=parked(side,i,fraction)
                normal=cabin(side,i)
                require(np.allclose(route.start,normal.start) and np.allclose(route.end,normal.end)
                        and np.allclose(route.t,normal.t),tag+" endpoints")
                gained[tag]=round(float(route.length-normal.length),5)
                if fraction==1.:
                    require(abs(gained[tag]-SERVICE)<1.e-5,"Reserve target")
                g=route.solid(LEAD) if fraction else lines[ident]
                clear(g,static,tag+" storage")
                clear(g,cabins,tag+" previous lead")
                cabins[ident]=g
            gaps[side]=c.distance(cabins[f"J{j}.1.cabin"],cabins[f"J{j}.2.cabin"])
            require(gaps[side]>.30,"Pair gap")
        test=dict(fraction=fraction,added_mm=gained,pair_gaps_mm=gaps,
                  right_to_duct_mm=min(c.distance(air["duct"],cabins[f"J5.{i}.cabin"]) for i in [1,2]),
                  front_to_slide_mm=min(c.distance(p["28"],cabins[f"J2.{i}.cabin"]) for i in [1,2]))
        require(test["right_to_duct_mm"]>.95,"Duct margin")
        if fraction in (0.,1.):
            print("Check tensioning and belt",flush=True)
            test["tension"]=adjustment(p,{**keep,**cabins})
        tests.append(test)
    return tests,cabins


def build():
    book,p,mods,fork,lines=load_trial()
    require(book["service_target"]==SERVICE,"Service target changed")
    tests,cabins=check(p,mods,fork,lines)
    groups={}
    for side,j in PORT.items():
        color=side
        if color not in COL:
            raise ValueError("Missing cable colour")
        groups[NAMES[side]+"路 · 舱内加长段"]=[
            (k+" · 代替同名基线",g,color) for k,g in cabins.items() if k.startswith(f"J{j}.")]
    path=HERE/"reserve.step"
    output=write(path,groups)
    lengths={}
    for label,g in c.leaves(path):
        k=label.split()[0]
        added=(c.vol(g)-c.vol(lines[k]))/(math.pi*LEAD**2)
        require(abs(added-SERVICE)<.01,k+" STEP length check")
        lengths[k]=round(added,5)
    report(HERE/"reserve.json",dict(baseline_sha256=book["exports"][0]["sha256"],
         alternative_sha256=digest(path),export=output,additional_mm=lengths,tests=tests))
    print("PASS",lengths,flush=True)


if __name__=="__main__":
    build()
