"""Rebuild and independently check the wire study against the actual STEP inputs.

Run at the repository root with python -m archive.hardware.r1b_fit.dock_wiring.check.
The checks use OpenCascade solids, never viewer meshes.
"""
from __future__ import annotations

import math
import numpy as np
from OCP.gp import gp_Trsf, gp_Pnt, gp_Dir, gp_Ax1
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform

from .geometry import (BASES, BOARD, EPS, HERE, MASS, MOVING, STEP, PIVOT, Z,
                       axis_hits, axis_probe, b, c, cylinder, digest, interference,
                       report, sources, world, yaw)
from .routes import (DRIVE_R, EXIT, JACKET, LEAD, LOOP, PILOT_R, STOP, TOOTH_HALF,
                     corner, cut_parts, fixed, limit_to_30, loop, point, rear_fork, to_board)
from .export import groups, wire_items, write


def require(condition, why):
    if not condition:
        raise ValueError(why)


def clear(shape, others, context):
    conflicts = interference(shape, others)
    require(not conflicts, f"{context} overlap, mm3: {conflicts}")


def diameter(part, side, s):
    hits = axis_hits(part, side, (s,0,0), (0,1,0), -35, 35)
    return 2*min(abs(x) for x in hits)


def original(p):
    rows = {}
    for side, idx in BASES.items():
        rear = side == 'rear'
        head = idx + int(rear)
        left_right = side in ('left','right')
        wire = axis_probe(side, 65 if left_right else 87, 141.94, JACKET)
        hits = interference(wire,p)
        expected = {'156','157','158','162'} if rear else {str(head+1)}
        require(set(hits)==expected, f"{side} centre probe: {hits}")
        body = p[str(head)]
        screw = p[str(head+1+int(rear))]
        magnet = p[str(head+2+int(rear))]
        dims = [diameter(p['42'],side,75 if left_right else 88),
                diameter(p[str(idx)],side,100), diameter(body,side,136),
                diameter(body,side,140.5), diameter(body,side,150),
                diameter(magnet,side,150),
                diameter(screw,side,138 if rear else 136),
                diameter(screw,side,140.5)]
        require(np.allclose(dims,[8.5,6.4 if rear else 8,7.5 if rear else 8,
                                  4.4,34.3,34,6.8,4]),f"{side} changed bores {dims}")
        rows[side] = dict(zip(("frame","arm","head_bore","screw_bore","pocket",
                               "magnet","screw_head","screw_shank"),dims))
        rows[side].update(centre_overlap_mm3=hits, screw_s=axis_hits(screw,side),
                          pocket_floor_s=axis_hits(body,side,(0,10,0),lo=141,hi=143))
    trace = {k:axis_hits(p[k]) for k in ('155','156','157','162','158','159')}
    require(trace['155']==[] and trace['156']==[115.8,124.] and trace['162']==[125.,131.],
            "Review the pivot cross-section")
    blocks = {}
    for deg in (-35,-34,34,35):
        v = c.common(p['155'],yaw(p['156'],deg))
        require((v>EPS)==(abs(deg)==35),f"Unexpected stop at {deg}")
        blocks[str(deg)] = round(v,6)
    return dict(diameters_mm=rows, rear_axis_s_mm=trace,
                tooth_gap_30_mm=round(9-12.2*.5-2.5*math.cos(math.pi/6),6),
                first_contact_deg=round(STOP,7), stop_intersection_mm3=blocks)


def trial(p, changes, items, tubes):
    fit = {**p,**changes}
    for k, shape in changes.items():
        clear(shape, {id_:g for id_,g in fit.items() if id_!=k}, f"trial {k}")
    checked = {}
    for key, tube in tubes.items():
        clear(tube,fit,key)
        clear(tube,checked,key)
        checked[key] = tube
    # The two independent wire ends abut existing J3 samples. Do not double
    # count the cylindrical gauges in the length of the existing sample.
    lengths = {}
    for pin, first in ((1,76),(2,79)):
        path = to_board(pin)
        end = fit[f"B{first+2}"]
        require(c.distance(tubes[f"J3.{pin}"],end)<1e-5, "J3 not continuous")
        require(np.allclose(path.t,[0,1,0]) and np.allclose(path.end,
                [-85,27.6,262.3 if pin==1 else 258.8]), "J3 not tangent")
        old = sum(c.vol(fit[f"B{i}"]) for i in range(first,first+3))/(math.pi*LEAD**2)
        require(abs(old-(4+4.2*math.pi/2+8.1))<.001, "Rev B exit changed")
        lengths[f"J3.{pin}"] = round(old + path.length + corner('rear').length
                                    + LOOP + rear_fork().length, 4)
    local = {k:c.distance(tubes[k],fit[i]) for k,i in (
        ('out','156'),('in','155'),('front','146'),('left','128'),('right','137'))}
    require(min(local.values())>.69, local)
    require(abs(c.vol(fit['128'])-c.vol(fit['137']))<.01,"L/R unequal")
    return dict(parts_checked=len(fit), modified_ids=sorted(changes),
                changed_volume_mm3={k:round(c.vol(g)-c.vol(p[k]),4) for k,g in changes.items()},
                route_mm={k:round(f.length,4) for k,(f,_,_) in items.items()},
                max_gauge_overlap_mm3=EPS, clearance_to_casting_mm=local,
                two_leads_gap_mm=c.distance(tubes['J3.1'],tubes['J3.2']),
                rear_estimate_to_plug_mm=lengths)


def fastener(screw, deg, slide=0):
    """Rotate the actual M4x8 STEP about its head face from the top access."""
    a = math.radians(deg)
    tr = gp_Trsf()
    tr.SetRotation(gp_Ax1(gp_Pnt(-137,0,Z),gp_Dir(0,1,0)), -a)
    rotated = BRepBuilderAPI_Transform(screw,tr,True).Shape()
    return c.move(rotated,x=9+1.4*math.cos(a)-slide,z=7.7*math.sin(a))


def assembly(p, fit):
    # Neither bearing nor pin can be fitted while the driver is in position.
    driver = axis_probe('rear',106,137,DRIVE_R)
    require(c.common(p['156'],driver)>1,"Unexpected original tool access")
    require(c.distance(fit['156'],driver)>=.29 and not axis_hits(fit['156']),
            "Rear driver is blocked")
    sweep = []
    for deg in range(91):
        bolt = fastener(p['158'],deg)
        d = c.distance(bolt,fit['156'])
        require(d>.30, f"Fastener catches in swivel at {deg}")
        sweep.append((d,deg))
    for x in np.linspace(0,10.4,27):
        bolt = fastener(p['158'],0,x)
        clear(bolt,{'head':fit['156'],'magnet':p['159']},f"bolt position {x}")
    require(np.allclose(c.bb(fastener(p['158'],0,10.4)),c.bb(p['158'])),"Wrong M4 pose")
    rigid = {}
    for side, n in BASES.items():
        if side=='rear':
            continue
        arm = fit[str(n)]
        tool = axis_probe(side,72,135.5,DRIVE_R)
        lead = fixed(side,5).solid()
        starting = c.move(p[str(n+1)],**{'left':dict(y=6),'right':dict(y=-6),
                                          'front':dict(x=-6)}[side])
        clear(lead,{'arm':arm,'driver':tool,'M4 before':starting,
                    'M4 seated':p[str(n+1)]},side+' tightening')
        gap = []
        for offset in np.linspace(0,5,11):
            swept = b.compound(list(fixed(side,offset).pieces(JACKET))[-3:])
            gap.append(c.distance(swept,arm))
        require(min(gap)>.60 and c.distance(tool,arm)>0,side+' temporary slot')
        rigid[side] = dict(offset_slot_gap_mm=min(gap),tool_to_wire_mm=c.distance(tool,lead))
    # Translating the short, straight outlet through the keyway. This says
    # nothing about pulling the rest of a real wire through a curved channel.
    insertion = {}
    for side, n in BASES.items():
        head = fit[str(n+(side=="rear"))]
        root = cylinder(point(side,EXIT,17),point(side,EXIT,18.5 if side=='rear' else 18),JACKET)
        steps = []
        for ds in range(0,19):
            dx,dy,_ = world(side,(ds,0,0))
            steps.append(c.distance(head,c.move(root,x=dx,y=dy)))
        require(min(steps)>.1, f"{side} outlet slot")
        insertion[side]=min(steps)
    gap, tight = min(sweep)
    return dict(driver_diameter_mm=2*DRIVE_R, trial_pilot_diameter_mm=2*PILOT_R,
                tooth_width_mm=round(2*TOOTH_HALF,6),
                tooth_side_web_mm=round(TOOTH_HALF-PILOT_R,5),
                driver_gap_mm=c.distance(fit['156'],driver),
                rotation_min_mm=gap, rotation_tightest_deg=tight, rotation_step_deg=1,
                axial_positions=27, temporary_slot=rigid, short_root_min_mm=insertion)


def swing(fit, tubes, original_tooth):
    """Each integer degree and the two inferred hard contacts.

    Rigid/rigid pairs with invariant relative pose need only one check. Attach
    the adjacent front socket to the moving head at the 320 mm docking pitch.
    """
    static = {k:g for k,g in fit.items() if k not in MOVING}
    static.update({k:v for k,v in tubes.items() if k not in ('loop','out')})
    moving = {k:fit[k] for k in MOVING}
    moving.update({f"other_{k}":c.move(fit[str(k)],x=-320) for k in range(146,155)})
    moving['out'] = tubes['out']
    clear(moving['out'],{k:v for k,v in moving.items() if k!='out'}, "head and neighbour")
    clear(moving['156'],{k:v for k,v in moving.items() if k.startswith('other_')},
          "front/rear interface")
    core = {k:v for k,v in static.items() if c.broad(c.bb(v),(-179,-58,222,-90,58,321))}
    poses, samples = [], []
    for deg in [-STOP,*range(-34,35),STOP]:
        route = loop(deg)
        shape = route.solid()
        # The additional 10 poses test cable reserve with the *old* stop.
        # These positions are not achievable by the exported 30 degree stop.
        overtravel = abs(deg)>30
        moved = {k:yaw(original_tooth if k=='156' and overtravel else g,deg)
                 for k,g in moving.items()}
        clear(shape,static,f"free loop vs chassis at {deg}")
        clear(shape,moved,f"free loop vs head at {deg}")
        clear(moved["out"],static,f"outlet at {deg}")
        clear(moved["156"],core,f"head at {deg}")
        clear(tubes["in"],moved,f"inlet at {deg}")
        clear(moved["other_146"],core,f"neighbour at {deg}")
        r = float(route.radii[0])
        z_min = float(route.segments[1][0][2]-r-JACKET)
        require(abs(route.length-LOOP)<1e-6 and np.allclose(route.t,[0,0,1]),"U tangent")
        require(np.allclose(route.start[2],corner('rear').end[2]),"U start")
        poses.append(dict(deg=round(deg,7),original_stop_only=overtravel,
                          radius_mm=round(r,5),bottom_z_mm=round(z_min,5),
                          short_leg_mm=round(float(route.start[2]-route.segments[0][1][2]),5)))
        if abs(deg) in (0,15,30,STOP):
            samples.append(dict(deg=round(deg,7),
                                head_fork_mm=c.distance(moved['156'],fit['155']),
                                loop_pin_mm=c.distance(shape,fit['162']),
                                loop_clip_mm=c.distance(shape,fit['163']),
                                loop_other_mm=c.distance(shape,moved["other_146"]),
                                loop_head_mm=c.distance(shape,moved['156']),
                                loop_fork_mm=c.distance(shape,fit['155']),
                                outlet_fork_mm=c.distance(moved["out"],fit['155'])))
    limits = []
    for deg in (-30.1,-30,-29.9,29.9,30,30.1):
        head = yaw(fit['156'],deg)
        gap = c.distance(head,fit['155'])
        volume = c.common(head,fit['155'])
        require((gap>0)==(abs(deg)<30) and (volume>EPS)==(abs(deg)>30), "trial stop")
        limits.append(dict(deg=deg,gap_mm=gap,intersection_mm3=round(volume,7)))
    return dict(pitch_mm=320, nominal_angle_deg=30, n=len(poses), max_overlap_mm3=EPS,
                trial_poses=sum(not row['original_stop_only'] for row in poses),
                trial_stop=limits,
                head_to_other_socket_mm=c.distance(fit['156'],moving['other_146']),
                outlet_to_other_socket_mm=c.distance(tubes['out'],moving['other_146']),
                checked_distances=samples, poses=poses)


def main():
    print("Reading vehicle and Rev B STEP", flush=True)
    p, labels = sources()
    result = dict(inputs={f.name:digest(f) for f in (STEP, MASS, BOARD)},
                  units="mm, degrees", assumptions=dict(root_station=EXIT, bundle_od=2*JACKET,
                        single_od=2*LEAD, free_loop=LOOP), original=original(p))
    changes = cut_parts(p)
    original_tooth = changes["156"]
    changes["156"] = limit_to_30(original_tooth)
    fit = {**p,**changes}
    items = wire_items()
    tubes = {k:r.solid(d) for k,(r,d,_) in items.items()}
    print("Checking trial and guides",flush=True)
    result["trial"] = trial(p,changes,items,tubes)
    print("Checking screw sequence",flush=True)
    result["assembly"] = assembly(p,fit)
    print("Sweeping yaw",flush=True)
    result["swing"] = swing(fit,tubes,original_tooth)
    rear, rigid = groups(fit,labels,tubes)
    result["exports"] = [write(HERE/(name+"_trial.step"),g)
                         for name,g in (("rear",rear),("fixed",rigid))]
    report(HERE/"check.json",result)
    print("Checks passed",result["exports"],flush=True)


if __name__=="__main__":
    main()
