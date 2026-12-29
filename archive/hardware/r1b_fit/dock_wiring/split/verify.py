"""Bench fit and cable clearance checks. Run as a module from the project root."""
from __future__ import annotations

import math
import numpy as np
from OCP.gp import gp_Ax1, gp_Pnt, gp_Dir, gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform

from ...battery.verify import envelope
from ..geometry import BASES, EPS, MOVING, Z, axis_hits, axis_probe, c, cylinder, interference, world, yaw
from ..routes import JACKET, LEAD, fixed, loop, rear_fork
from .arm import (BREAK, FASTENER, HERE, M3_AT, M4_HEAD_D, M4_HEAD_H, M4_LENGTH, M4_RELIEF_D,
                  POCKET_DIAMETER, POCKET_OFFSET, SPLIT, arm_path, arm_relief_depth,
                  flange_bolts, key, m4_bearing, off_axis, seat_path)
from .harness import PORT, SAMPLES, offset_curve, routes

PREVIOUS=HERE.parent/'rear_trial.step'
OLD_KEYS={'128','137','146','155','156'}


def require(cond, why):
    if not cond:
        raise ValueError(why)


def clear(x,others,label):
    hits=interference(x,others)
    require(not hits,f"{label} overlaps (mm3) {hits}")


def translated(x,side,ds):
    dx,dy,_=world(side,(ds,0,0))
    return c.move(x,x=dx,y=dy) if ds else x


def wrong_key(side):
    t=gp_Trsf()
    axis=world(side,(1,0,0))-[0,0,Z]
    t.SetRotation(gp_Ax1(gp_Pnt(0,0,Z),gp_Dir(*axis)),math.pi)
    return BRepBuilderAPI_Transform(key(side),t,True).Shape()


def make_wires():
    out={}
    for side,j in PORT.items():
        for pin in (1,2):
            for seg,r in routes(side,pin).items():
                out[f"J{j}.{pin}.{seg}"]=r.solid(LEAD)
    out["rear.out"]=seat_path("rear").solid()
    out["rear.in"]=rear_fork().solid()
    out["rear.loop"]=loop(0).solid()
    return out


def fit_check(p,mods,fork,lines):
    """Check all new solids against donor hardware, each other and the drawer stroke."""
    retained={k:v for k,v in p.items() if k not in OLD_KEYS | SAMPLES}
    # These screws keep the original IDs, but have new cap and shank envelopes.
    # Check them against retained chassis parts as well as the new trial solids.
    for side,bolt in FASTENER.items():
        for k,x,y,z in flange_bolts(side):
            limits=axis_hits(p[k],side,(0.,y,z))
            require(limits==[x-M4_LENGTH["M4-FL"],x+M4_HEAD_H],side+" M4 flange extent")
            clear(p[k],{i:g for i,g in retained.items() if i!=k},k+" M4 flange")
        clear(p[bolt],{i:g for i,g in retained.items() if i!=bolt},bolt+" M4 back")
    trial={"155":fork}
    for s,m in mods.items():
        trial.update({s+"."+k:g for k,g in m.items().items()})
    drawer=dict(envelope(allowance=.30))
    seen={}
    for k,obj in {**trial,**lines}.items():
        clear(obj,retained,k+" donor")
        clear(obj,seen,k+" new")
        clear(obj,drawer,k+" drawer")
        seen[k]=obj
    inner={}
    for side,j in PORT.items():
        for pin in (1,2):
            k=f"J{j}.{pin}"
            g=lines[k+".cabin"]
            outer=lines[k+".tail"]
            require(c.distance(g,outer)<1.e-5,k+" reaches terminal")
            plug=p[f"B{105+3*(j-2)}"]
            require(c.distance(outer,plug)>.01 and c.distance(outer,plug)<1.,k+" enters plug")
            if side!='rear':
                require(c.distance(lines[k+".link"],g)<1.e-5,k+" M6 connection")
                require(c.distance(lines[k+".link"],lines[k+".seat"])<1.e-5,k+" seam")
            else:
                require(c.distance(lines['rear.in'],g)<1.e-5,k+" rear connection")
            inner[k]=dict(frame=c.distance(g,p['42']),
                          neighbour=c.distance(g,p[{'front':'28','rear':'C7',
                                                     'left':'24','right':'25'}[side]]))
    min_gap=min(c.distance(lines[f"J{j}.1.cabin"],lines[f"J{j}.2.cabin"])
                for j in PORT.values())
    require(min_gap>.3,"wire pair spacing")
    drawer_gap=min(c.distance(g,drawer['M7 body']) for g in
                   (mods['front'].arm,mods['front'].seat,lines['J2.1.cabin'],lines['J2.2.cabin']))
    require(drawer_gap>.3,"drawer envelope")
    return dict(original_parts=len(p), retained=len(retained), new_parts=len(trial),
                cables=len(lines), unacceptable_overlap_mm3=EPS, cabin_clearances_mm=inner,
                min_pair_gap_mm=min_gap, drawer_sweep_mm=135, drawer_yz_allowance_mm=.30,
                front_to_swept_drawer_body_mm=drawer_gap)


def before_split(p, old, lines):
    """Recheck both conductors in the original one-piece trial at the same ports."""
    records={}
    for side,j in PORT.items():
        if side=='rear':
            continue
        body=old[str(BASES[side])]
        magnet=str(int(FASTENER[side])+1)
        parts={'arm':body,'bolt':p[FASTENER[side]],'magnet':p[magnet],'frame':p['42']}
        pair=[]
        for pin in (1,2):
            tag=f"J{j}.{pin}"
            base=fixed(side)
            if side!='front':
                base.segments[-1]=(base.segments[-1][0],world(side,(BREAK[side],0,0)))
                base.end=base.segments[-1][1]
                base.length-=11
            entry=routes(side,pin)['cabin'].start
            g=offset_curve(base,entry-base.end).solid(LEAD)
            clear(g,parts,tag+" previous")
            require(c.distance(g,lines[tag+".cabin"])<1.e-5,"old path discontinuous")
            pair.append(g)
            records[tag]=c.distance(g,body)
        require(c.distance(*pair)>.38,side+" old pair")
    return records


def pocket_fit(side,seat,cup):
    """Probe both pocket walls and the installed cup, away from the M4 bore and lead slot."""
    r = POCKET_DIAMETER / 2
    for s in (143.,150.,158.):
        for axis in ((0,1,0),(0,0,1)):
            walls = axis_hits(seat,side,(s,0,0),axis,-18.,18.)
            rim = axis_hits(cup,side,(s,0,0),axis,-40,40)
            require(walls==[-r,r], f"{side} pocket {s} {walls}")
            require(rim[0]==-17 and rim[-1]==17, f"{side} magnet {s} {rim}")
    floor = axis_hits(seat,side,(0.,9.,0.))[-1]
    base = axis_hits(cup,side,(0.,9.,0.))[0]
    require(abs(floor-SPLIT-POCKET_OFFSET)<1e-6 and base==142., side+" pocket floor")
    return dict(diameter_mm=round(walls[1]-walls[0],6), cup_mm=rim[-1]-rim[0],
                radial_gap_mm=round(walls[1]-rim[-1],6), bottom_gap_mm=round(base-floor,6))


def check_head(side,m,bolt):
    """Measure actual sections, including after STEP export and re-import."""
    rear=side=='rear'
    bearing=m4_bearing(rear)
    top=bearing-M4_HEAD_H
    # At radius 3 the ray passes through the head overhang and the seat floor.
    require(axis_hits(bolt,side,(0.,3.,0.))==[top,bearing],side+" M4 head height/position")
    require(axis_hits(m.seat,side,(0.,3.,0.))[0]==bearing,side+" M4 bearing moved")
    for part,station,diameter,label in (
            (bolt,bearing-1.,M4_HEAD_D,"head"),
            (m.seat,bearing-.4,M4_RELIEF_D,"seat"),
            (m.arm,SPLIT-3.,M4_RELIEF_D,"arm")):
        edges=axis_hits(part,side,(station,0.,0.),(0,1,0),-5.,5.)
        require(edges==[-diameter/2,diameter/2],f"{side} M4 {label} section {edges}")
    bottom=axis_hits(m.arm,side,(0.,3.,0.))[-1]
    gap=c.distance(m.arm,bolt)
    require(abs(SPLIT-bottom-arm_relief_depth(rear))<1e-5 and
            abs(gap-(top-bottom))<1e-5 and gap>=.5,side+" M4 head clearance")
    return dict(head_diameter_mm=M4_HEAD_D,head_height_mm=M4_HEAD_H,
                relief_diameter_mm=M4_RELIEF_D,arm_depth_mm=round(SPLIT-bottom,5),
                gap_mm=gap)


def bench(side,p,m,lines):
    rear=side=='rear'
    m4=p[FASTENER[side]]
    mag=p[str(int(FASTENER[side])+1)]
    head_fit=check_head(side,m,m4)
    driver=axis_probe(side,88,m4_bearing(rear)-M4_HEAD_H,1.5)
    clear(driver,{'seat':m.seat,'magnet':mag,'M4':m4},side+" M4 access")
    require(c.distance(driver,m4)<1e-5,side+" driver must meet head")
    require(c.distance(m.arm,m.seat)<1e-5,"open joining faces")
    bad=c.common(m.arm,wrong_key(side))
    require(bad>1,side+" anti-roll key ineffective")
    tool_gaps=[]
    for pos,bolt in zip((M3_AT,-M3_AT),m.bolts):
        tool=off_axis(side,pos,65,130.5,2.5)
        clear(tool,{'link':m.arm,'holder':m.seat,'bolt':bolt},side+" tool")
        require(c.distance(tool,bolt)<1.e-5,side+" M3 head")
        tool_gaps.append(c.distance(tool,m.arm))
        # Envelopes for approach from the inboard side of the off-vehicle arm.
        head=off_axis(side,pos,94,133.5,2.75)
        rod=off_axis(side,pos,100,143.5,1.5)
        for g in (head,rod):
            clear(g,{'link':m.arm,'seat':m.seat,'nut1':m.inserts[0],'nut2':m.inserts[1]},
                  side+" M3 approach")
    g=seat_path(side).solid()
    seat_gap=c.distance(m.seat,g)
    arm_gap=None
    if not rear:
        arm_gap=c.distance(m.arm,arm_path(side).solid())
        require(arm_gap>=.69,"arm channel")
    require(seat_gap>=.69,"seat channel")
    moving={'M4':m4,'magnet':mag,'seat':m.seat,'leads':g}
    # Axial placement with M3 screws out and M4 locked in. The moving
    # guide on the rear clears the cut-out, even at the beginning of insertion.
    steps=[*np.arange(0,5.1,.5),6.,8.,10.,12.,15.,20.]
    for ds in steps:
        for k,x in moving.items():
            clear(translated(x,side,ds),{'arm':m.arm},f"{side} {k} at {ds}")
    # A straight piece of lead is drawn into the fixed arm as the joint closes.
    if not rear:
        pt=seat_path(side).end
        for travel in [5.,10.,20.]:
            extra=cylinder(pt,pt+world(side,(travel,0,0))-[0,0,Z],JACKET)
            clear(extra,{'arm':m.arm,'seat':translated(m.seat,side,travel)},side+" feed")
    else:
        require(c.distance(g,lines["rear.loop"])<1e-5,"A mouth")
    return dict(pocket=pocket_fit(side,m.seat,mag),m4=head_fit,
                m4_driver_to_seat_mm=c.distance(driver,m.seat),m3_tool_to_link_mm=tool_gaps,
                key_reversed_intersection_mm3=round(bad,4),insertion_poses=len(steps),
                seat_channel_mm=seat_gap,link_channel_mm=arm_gap,
                printed_volume_change_cm3=round((c.vol(m.arm)+c.vol(m.seat)
                    -c.vol(p[str(BASES[side]+int(rear))]))/1000,4))


def dock_parts(side,mods,p,lines):
    out=mods[side].items()
    idx=int(FASTENER[side])
    out.update({str(i):p[str(i)] for i in range(idx,idx+4)})
    if side=='rear':
        out['out']=lines['rear.out']
        out['bush']=p['157']
    else:
        out.update({k:v for k,v in lines.items()
                    if k.startswith(f"J{PORT[side]}.") and k.endswith((".seat",".link"))})
    return out


def swing(p,mods,fork,lines):
    """The opposing front carrier remains seated through the entire sweep."""
    rear=dock_parts('rear',mods,p,lines)
    front={f"mate.{k}":c.move(g,x=-320) for k,g in dock_parts('front',mods,p,lines).items()}
    for k,g in rear.items():
        clear(g,front,k+" mating face")
    left=dock_parts('left',mods,p,lines)
    right=dock_parts('right',mods,p,lines)
    for k,g in right.items():
        clear(c.move(g,y=-320),left,k+" lateral mate")
    static={k:v for k,v in p.items() if k not in MOVING|OLD_KEYS|SAMPLES}
    static['155']=fork
    static.update({k:g for k,g in lines.items() if k not in ('rear.out','rear.loop')})
    zone={k:g for k,g in static.items() if c.broad(c.bb(g),(-270,-85,220,-91,86,324))}
    log=[]
    for deg in range(-30,31):
        moving={k:yaw(g,deg) for k,g in {**rear,**front}.items()}
        arc=loop(deg)
        free=arc.solid()
        clear(free,static,f"loop vs body {deg}")
        clear(free,moving,f"loop vs head {deg}")
        for k,g in moving.items():
            clear(g,zone,f"{k} vs frame/fork at {deg}")
        if deg in (-30,-15,0,15,30):
            log.append(dict(angle=deg,bend_radius=round(arc.radii[0],5),
                fork_to_carrier=c.distance(moving['seat'],fork),
                fork_to_screw=min(c.distance(moving[k],fork) for k in ('bolt1','bolt2')),
                stop_gap=c.distance(moving['arm'],fork),clip_to_loop=c.distance(free,p['163'])))
    for sign in (-1,1):
        for angle in (29.9,30.,30.1):
            arm=yaw(rear['arm'],angle*sign)
            require((c.distance(arm,fork)>0)==(angle<30.) and
                    (c.common(arm,fork)>EPS)==(angle>30.),'stop angle')
    return dict(pitch_mm=320,poses=61,step_deg=1,samples=log,stop_contact_deg=30.)
