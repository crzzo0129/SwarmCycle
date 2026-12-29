"""Build a colour STEP, the standalone rear trial and an itemised wire budget."""
from __future__ import annotations

import csv
import math

from ..geometry import BASES, BOARD, MASS, NAMES, STEP, c, cylinder, digest, report, sources, world
from ..export import COL, write, style
from .arm import (FASTENER, HERE, M4_HEAD_D, M4_HEAD_H, M4_LENGTH,
                  flange_bolts, m4_bearing, make)
from .harness import PORT, STRIP, SERVICE, WIRE, budgets, check_endpoints
from .verify import PREVIOUS, before_split, bench, fit_check, make_wires, require, swing

TAGS={"front":"F","rear":"B","left":"L","right":"R"}
FINISH={"arm":"arm","seat":"swing","bolt1":"steel","bolt2":"steel",
        "insert1":"bush","insert2":"bush"}
PARTS={"arm":"连杆","seat":"可拆磁座","bolt1":"M3×10 A","bolt2":"M3×10 B",
       "insert1":"M3 嵌件 A","insert2":"M3 嵌件 B"}
COL.update(front="D98327",rear="D44733",left="7D54B2",right="07887B")


def with_socket_heads(donor):
    """Adapt the historical STEP's 20 low heads only in the split assembly."""
    parts=donor.copy()
    for side,key in FASTENER.items():
        rear=side=="rear"
        screws=[(key,m4_bearing(rear),0.,0.,1,"M4-08" if rear else "M4-10")]
        screws.extend((*f,-1,"M4-FL") for f in flange_bolts(side))
        for ref,bearing,y,z,sign,kind in screws:
            length=M4_LENGTH[kind]
            origin=world(side,(bearing,y,z))
            tip=world(side,(bearing+sign*length,y,z))
            top=world(side,(bearing-sign*M4_HEAD_H,y,z))
            screw=c.fuse(cylinder(origin,tip,2.),cylinder(origin,top,M4_HEAD_D/2))
            # Both the old Ø6.8 × 2.5 and the current Ø7 × 4 envelopes must
            # fit the new solid. Reject a shifted, renumbered or different bolt.
            v=c.vol(donor[ref])
            # The historical flange shank was drawn 0.2 mm short.
            old_length=11.8 if kind=="M4-FL" else length
            old=math.pi*(4*old_length+3.4**2*2.5)
            require(min(abs(v-old),abs(v-c.vol(screw)))<1e-4 and
                    abs(c.common(screw,donor[ref])-v)<1e-4,
                    f"Unexpected {side} M4 at STEP id {ref}")
            parts[ref]=screw
    return parts


def records(p,labels,mods,fork,wires):
    def original(k):
        key=str(k)
        return (key+" · "+labels[key],p[key],style(key))
    data={}
    for side,j in PORT.items():
        group=TAGS[side]
        stem=f"{group} · {NAMES[side]}"
        data[stem+"分体结构"]=[
            (f"{group}.{k} · {NAMES[side]}{PARTS[k]}",q,FINISH[k])
            for k,q in mods[side].items().items()]
        if side=='rear':
            originals=[("155 · 后固定叉及导口",fork,"arm")]+[original(i) for i in range(157,168)]
        else:
            originals=[original(i) for i in range(BASES[side]+1,BASES[side]+9)]
        data[stem+"磁铁及紧固件"]=originals
        data[stem+"走线量规"]=[
            (tag+" · "+NAMES[side]+"线束参考",g,side)
            for tag,g in wires.items()
            if tag.startswith(f"J{j}.") or (side=='rear' and tag.startswith("rear."))]
    data["参考 · 原车架及 MAG4 端子"]=[original("42"),original("B0"),
        *[original(f"B{i}") for i in [96,97,98,99,*range(103,115)]]]
    return data


def previous():
    changed={}
    for filename in (PREVIOUS,PREVIOUS.with_name("fixed_trial.step")):
        for name,g in c.leaves(filename):
            i=name.split()[0]
            if i in ('128','137','146','155','156'):
                changed[i]=g
    require(len(changed)==5,"Previous trial needed")
    return changed


def save_csv(rows):
    with (HERE/"wires.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.writer(f)
        w.writerow(["磁铁","端子","一体接入含剥线_mm","分体外段_mm","舱内_mm","板端样段_mm",
                    "磁铁到插头外表_mm","绝缘伸入_mm","剥线_mm","分体接入总长_mm","标称线长_mm",
                    "接好后剩余_mm","后路弯内外偏移预算_mm","装配检修目标_mm","含预算所需_mm","预算后余量_mm"])
        for r in rows:
            dims=[r['base_insulation']+STRIP,*[r[k] for k in (
                'holder_through_port','inside','plug_tail','to_face','depth','strip','to_clamp',
                'stock','allowance','free_bend_offset','service_target','with_service','margin')]]
            w.writerow([NAMES[r['side']],r['pin'],*[f"{x:.3f}" for x in dims]])


def build():
    print("Read STEP inputs",flush=True)
    donor,labels=sources()
    p=with_socket_heads(donor)
    old=previous()
    data={"units":"mm", "inputs":{x.name:digest(x) for x in (
        STEP,MASS,BOARD,PREVIOUS,PREVIOUS.with_name("fixed_trial.step"))},
        "stock":WIRE,"strip":STRIP,"service_target":SERVICE,
        "rows":budgets(check_endpoints(p))}
    print("Create four split assemblies and route all eight leads",flush=True)
    modules={s:make(s,p) for s in PORT}
    paths=make_wires()
    fork=old['155']
    print("Check tool, key and extraction envelopes",flush=True)
    data["assembly"]={s:bench(s,p,m,paths) for s,m in modules.items()}
    data["prior_clearances"]=before_split(donor,old,paths)
    print("Check cables, drawer and chassis",flush=True)
    data["fit"]=fit_check(p,modules,fork,paths)
    print("Sweep yaw with mating head",flush=True)
    data["swing"]=swing(p,modules,fork,paths)
    print("STEP write and re-import",flush=True)
    all_items=records(p,labels,modules,fork,paths)
    mechanical={k:v for k,v in all_items.items() if k.startswith("B ·") and "量规" not in k}
    data["exports"]=[write(HERE/"split_docks.step",all_items),write(HERE/"rear_split.step",mechanical)]
    for x in data["exports"]:
        x["sha256"]=digest(HERE/x["file"])
    save_csv(data["rows"])
    report(HERE/"checks.json",data)
    print("PASS",data["exports"],flush=True)


if __name__=="__main__":
    build()
