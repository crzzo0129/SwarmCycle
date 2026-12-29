"""Four nominal pairs at their actual Rev B pins. Geometry and wire budget in mm."""
from __future__ import annotations

import math
import numpy as np

from ..geometry import c
from ..routes import LEAD, LOOP, Route, fixed, rear_fork, to_board, unit
from .arm import BREAK, arm_path, seat_path

PORT = {"front":2, "rear":3, "left":4, "right":5}
WIRE = 300.    # product listing, not a measurement
STRIP = 7.     # Phoenix Contact 1840366, bare conductor
SERVICE = 20.  # design target only: 10 handling + 10 rework
SEPARATION = 1.70
# Replace only wire samples. Plug and PCB positions remain as exported.
SAMPLES = {f"B{i}" for i in range(70,94)}


def rounded(waypoints, radii):
    """Fillet a spatial polyline with exact lines and tangent circular arcs."""
    pts = np.asarray(waypoints, dtype=float)
    if len(radii)!=len(pts)-2:
        raise ValueError("One radius per corner")
    path = Route(pts[0])
    for a, b, c0, r in zip(pts,pts[1:],pts[2:],radii):
        before, after = unit(b-a), unit(c0-b)
        angle = math.acos(np.clip(before@after,-1,1))
        if angle<1e-7:
            continue
        setback = r*math.tan(angle/2)
        normal = unit(after-before*(before@after))
        first = b-before*setback
        if (first-path.end)@before < -1e-7:
            raise ValueError(f"No room for R{r} at {b}")
        if np.linalg.norm(first-path.end)>1e-7:
            path.line(first)
        path.bend(first+normal*r,math.degrees(angle),before)
    if np.linalg.norm(path.end-pts[-1])>1e-7:
        path.line(pts[-1])
    return path


def cabin(side, pin):
    """Meet J2 at its elbow, J3/4 at their free ends, J5 at the outward turn."""
    if side=='rear':
        return to_board(pin)
    z = {2:253.2,4:271.4,5:280.5}[PORT[side]] - 3.5*(pin-1)
    d = .5*SEPARATION*(1 if pin==1 else -1)
    if side=='front':
        top=295+d
        # Move off the 6S gauge, between the sliding M5 block and Pi area.
        return rounded([(84,0,top),(82,0,top),(51,23.45,top-8.5),
                        (-85,23.45,z),(-85,35.7,z)], [5,10,11.5])
    if side=='left':
        # The first bend starts INSIDE M6, before the narrow vertical drop.
        y=-63.7+d
        return rounded([(0,-74,295+d),(0,y,295+d),(0,y,281.8+d*1.05),
                        (-63.3,-57.35,z+4),(-78.5,-16.8,z+1.5),
                        (-85,15,z),(-85,27.6,z)], [7.3,6,6,12,10])
    # Cross side-by-side above the cooling duct (z=280) and below the
    # M6 boss. Stacking the two leads here cuts into the duct keepout.
    shift=1.15 if pin==1 else -1.15
    return rounded([(-d,74,295),(-d,63+shift,295),(-d,63+shift,282.55),
                    (-85,61.5+shift,z),(-85,52.2,z)], [5.25,5.25,6.5])


def port_tail(side,pin):
    """Model insulation ends 2.7 inside plug face; do not count this twice."""
    z = [253.2,262.3,271.4,280.5][PORT[side]-2]-3.5*(pin-1)
    y = 1 if side=='right' else -1
    bend=(Route((-76.8,39.9,z)).line((-80.8,39.9,z))
          .bend((-80.8,39.9+4.2*y,z)))
    return bend if side=='front' else bend.line((-85.,39.9+12.3*y,z))


def check_endpoints(p):
    """Measure both housing entry plane and insulation endpoint from Rev B."""
    measured={}
    for side,j in PORT.items():
        for pin in (1,2):
            idx = 70+6*(j-2)+3*(pin-1)
            bodies = [p[f"B{i}"] for i in range(idx,idx+3)]
            mouth=c.bb(p[f"B{105+3*(j-2)}"])[0]
            length=sum(c.vol(piece) for piece in bodies)/(math.pi*LEAD**2)
            route=port_tail(side,pin)
            if side=='front':
                # Original Rev B adds a free 8.1 stub here, now taken by the R11.5 arc.
                route.line((-85,27.6,route.end[2]))
            start=route.start
            stop=route.end.copy()
            if side=='right':
                stop[1]=2*39.9-stop[1]
            q=c.bb(bodies[0])
            r=c.bb(bodies[2])
            delta = start[0]-mouth
            if (not np.allclose(start,[q[3],(q[1]+q[4])/2,(q[2]+q[5])/2])
                or not np.allclose(stop,[(r[0]+r[3])/2,r[1],(r[2]+r[5])/2])
                or abs(length-route.length)>.001 or abs(delta-2.7)>.0001):
                raise ValueError(f"Check new terminal J{j}.{pin}")
            measured[f"J{j}.{pin}"]=round(float(delta),5)
    return measured


def offset_curve(path, end_offset):
    """Parallel-transport the wire offset backwards. Curvature affects wire length."""
    v=np.array(end_offset,float)
    if abs(path.t@v)>1e-6:
        raise ValueError("Non-transverse end offset")
    reverse=[]
    for seg in reversed(path.segments):
        if len(seg)==2:
            reverse.append((seg[1]+v,))
        else:
            o,x,y,a=seg
            t,e=unit(y),unit(x)
            n=np.cross(e,t)
            normal=(v@n)*n
            radial=v@(math.cos(a)*e+math.sin(a)*t)
            reverse.append((o+normal,math.degrees(a),t))
            v=normal+radial*e
    result=Route(path.start+v)
    for step in reversed(reverse):
        if len(step)==1:
            result.line(*step)
        else:
            result.bend(*step)
    if np.linalg.norm(result.end-path.end-end_offset)>1e-6:
        raise ValueError("Lead displacement")
    return result


def routes(side,pin):
    inside=cabin(side,pin)
    tail=port_tail(side,pin)
    if not np.allclose(inside.end,tail.end) or not np.allclose(inside.t,-tail.t):
        raise ValueError("Plug connection")
    if side=='rear':
        return {"cabin":inside,"tail":tail}
    arm=arm_path(side)
    seat=seat_path(side)
    inner=offset_curve(arm,inside.start-arm.end)
    outer=offset_curve(seat,inner.start-seat.end)
    if not np.allclose(inner.t,(inside.segments[0][1]-inside.start)/
                       np.linalg.norm(inside.segments[0][1]-inside.start)):
        raise ValueError("Continuity")
    return {"seat":outer, "link":inner,"cabin":inside,"tail":tail}


def budgets(terminal_depths):
    rows=[]
    for side,j in PORT.items():
        for pin in (1,2):
            tag=f"J{j}.{pin}"
            r=routes(side,pin)
            if side=="rear":
                # Constant-length moving gauge. A worst-side bend offset allowance
                # covers two quarter-turns on the head, U and one fork quarter-turn.
                outside = seat_path(side).length+LOOP+rear_fork().length
                old=outside
                offset=.5*SEPARATION*(5*math.pi/2)
            else:
                outside = r['seat'].length+r['link'].length
                base=fixed(side)
                v=r['cabin'].start-arm_path(side).end
                # Original left/right straight gauge went 11 mm beyond our split
                # into the drop. Stop it early enough to make a tangent bend.
                old=offset_curve(base,v).length-(BREAK[side]-abs(base.end[:2]).max())
                offset=0.
            run=r['cabin'].length+r['tail'].length
            insulated=outside+run
            full=insulated+STRIP
            conservative=full+offset
            row=dict(side=side,pin=tag,base_insulation=old+run,
                     holder_through_port=outside,inside=r['cabin'].length,
                     plug_tail=r['tail'].length,depth=terminal_depths[tag],
                     to_face=insulated-terminal_depths[tag],insulation=insulated,
                     free_bend_offset=offset,strip=STRIP,to_clamp=full,
                     allowance=WIRE-full,net_after_offset=WIRE-conservative,
                     service_target=SERVICE,with_service=conservative+SERVICE,
                     stock=WIRE,margin=WIRE-conservative-SERVICE)
            rows.append({k:round(float(v),4) if not isinstance(v,str) else v for k,v in row.items()})
    return rows
