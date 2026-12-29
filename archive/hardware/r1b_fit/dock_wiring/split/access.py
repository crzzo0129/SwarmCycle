"""Installation and tool checks on the *read back* assembly. No physical load test."""
from __future__ import annotations

import json
import math

import numpy as np

from ..geometry import BOARD, MASS, NAMES, STEP, axis_probe, c, digest, interference, report, sources
from ..export import write
from ..routes import JACKET, LEAD
from .arm import FASTENER, HERE, M3_AT, M4_HEAD_D, M4_LENGTH, Module, m4_bearing, off_axis, seat_path
from .deliver import TAGS
from .harness import PORT, SAMPLES, STRIP, budgets, check_endpoints
from .verify import (OLD_KEYS, PREVIOUS, bench, clear, fit_check, require,
                     swing, translated)


def load_trial():
    book=json.loads((HERE/"checks.json").read_text(encoding="utf-8"))
    for path in (STEP,MASS,BOARD,PREVIOUS,PREVIOUS.with_name("fixed_trial.step")):
        require(book["inputs"][path.name]==digest(path),f"Stale source {path.name}")
    assemblies=[]
    for row in book["exports"]:
        path=HERE/row["file"]
        require(digest(path)==row["sha256"],f"Stale output {path.name}")
        items={label.split()[0]:q for label,q in c.leaves(path)}
        require(len(items)==row["parts"],"STEP part count")
        assemblies.append(items)
    full,rear=assemblies
    for k,q in rear.items():
        require(abs(c.vol(q)-c.vol(full[k]))<.01 and
                np.allclose(c.bb(q),c.bb(full[k]),atol=.01),f"Rear subassembly {k}")

    def one(side):
        def get(k):
            return full[TAGS[side]+"."+k]
        return Module(side,get("arm"),get("seat"),[get("bolt1"),get("bolt2")],
                      [get("insert1"),get("insert2")])

    p,_=sources()
    p.update({k:g for k,g in full.items() if k in p and k!="155"})
    wires={k:g for k,g in full.items() if k.startswith(("J","rear."))}
    return book,p,{s:one(s) for s in PORT},full["155"],wires


def wire_length_audit(book,p,lines):
    """An independent volume/area length estimate from each exported round tube."""
    require(book["rows"]==budgets(check_endpoints(p)),"Stale budget")
    differences={}
    for r in book["rows"]:
        pin=r["pin"]
        physical=sum(c.vol(q)/(math.pi*LEAD**2) for k,q in lines.items() if k.startswith(pin+"."))
        if r["side"]=="rear":
            physical+=sum(c.vol(q)/(math.pi*JACKET**2) for k,q in lines.items() if k.startswith("rear."))
        err=abs(physical+STRIP-r["to_clamp"])
        require(err<.01,f"{pin} exported lead length differs by {err}")
        differences[pin]=round(err,6)
    return differences


def installation(side,m,p,static):
    """Magnet insertion, M4 approach, vehicle-side withdrawal, driver shaft space."""
    i=int(FASTENER[side])
    magnet={str(j):p[str(j)] for j in range(i+1,i+4)}
    fixtures={"seat":m.seat,"insert1":m.inserts[0],"insert2":m.inserts[1]}
    rear=side=="rear"
    # Check the envelopes of the full screw shank and head as it approaches.
    bearing=m4_bearing(rear)
    length=M4_LENGTH["M4-08" if rear else "M4-10"]
    for last,radius in ((bearing,M4_HEAD_D/2),(bearing+length,2.)):
        clear(axis_probe(side,95.,last,radius),{**fixtures,**magnet},side+" M4 insertion")
    base=seat_path(side)
    gap=math.inf
    # Start clear of even the deep front recess. The loose end slides through
    # the guide by this distance before the arm and the board are installed.
    for ds in range(36):
        body={k:translated(obj,side,ds) for k,obj in magnet.items()}
        path=seat_path(side,ds)
        require(np.allclose(path.end,base.end) and abs(path.length-base.length-ds)<1e-6,
                side+" sliding tail")
        for k,part in body.items():
            clear(part,fixtures,k+" moving magnet")
        wire=path.solid()
        clear(wire,{**body,**fixtures},side+" quarter bend "+str(ds))
        if ds in (0,1,2,5,10,15,20,25,30,35):
            gap=min(gap,c.distance(m.seat,wire))
    require(gap>=.69,side+" insert slot")
    obstacles={**static,**fixtures,"arm":m.arm}
    tool=[]
    for pos in (M3_AT,-M3_AT):
        clear(off_axis(side,pos,120.5,130.5,2.75),obstacles,side+" M3 removal 10")
        clear(off_axis(side,pos,102.,130.5,2.50),obstacles,side+" small driver")
        conflicts=interference(off_axis(side,pos,74.,130.5,2.50),obstacles)
        tool.append({"station_mm":pos,"long_tool_hits":sorted(conflicts)})
    return dict(preformed_bend_and_magnet_positions=36,step_mm=1,
                sampled_slot_clearance_mm=gap,m3_withdrawal_mm=10.,
                short_shaft_length_mm=28.5,long_shaft_length_mm=56.5,tool=tool)


def plugs(p,wires):
    """Probe pure translation only. A real wire can flex with its support released."""
    result={}
    for j in PORT.values():
        board=p["42"]
        housing=p[f"B{105+3*(j-2)}"]
        tail=[wires[f"J{j}.{pin}.tail"] for pin in (1,2)]
        for obj,d in [(housing,7.7),*[ (w,1.55) for w in tail]]:
            require(c.distance(c.move(obj,x=-d+.1),board)>.09,"early frame contact")
            require(c.distance(c.move(obj,x=-d),board)<.0001,"frame contact")
            require(c.common(c.move(obj,x=-d-.1),board)>1.e-5,"expected frame blocking")
        result["J"+str(j)]=dict(housing_to_frame_stroke_mm=7.7,
                                tail_as_rigid_to_frame_stroke_mm=1.55)
    return result


def single(name,item,label,kind):
    root=HERE/"parts"
    root.mkdir(exist_ok=True)
    path=root/(name+".step")
    row=write(path,{"分体首件 · 仅供试装":[(label,item,kind)]})
    row["sha256"]=digest(path)
    return row


def build():
    book,p,mods,fork,lines=load_trial()
    data={"exports":book["exports"],"units":"mm",
          "volume_length_error_mm":wire_length_audit(book,p,lines)}
    print("Inspect removable plugs and preformed bends",flush=True)
    data["plug_tests"]=plugs(p,lines)
    static={k:g for k,g in p.items() if k not in OLD_KEYS|SAMPLES}
    static.update({"155":fork,**lines})
    data["installation"]={}
    for side,m in mods.items():
        print("Loading",side,flush=True)
        data["installation"][side]=installation(side,m,p,static)
    print("Recheck contacts and approach in the imported assembly",flush=True)
    data["fit"]=fit_check(p,mods,fork,lines)
    data["bench"]={s:bench(s,p,m,lines) for s,m in mods.items()}
    data["swing"]=swing(p,mods,fork,lines)
    print("Write trial pieces",flush=True)
    pieces=[single("rear-fork",fork,"后固定叉 · 含导口 B","arm")]
    for side,m in mods.items():
        pieces.append(single(side+"-arm",m.arm,NAMES[side]+"连杆","arm"))
        pieces.append(single(side+"-seat",m.seat,NAMES[side]+"磁座","swing"))
    data["single_parts"]=pieces
    report(HERE/"access.json",data)
    print("PASS",len(pieces),"individual parts",flush=True)


if __name__=="__main__":
    build()
