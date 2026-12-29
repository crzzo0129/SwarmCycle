"""Offline assembly viewer. Shape positions come from the actual exported STEP."""
from __future__ import annotations

import json

from ..geometry import NAMES, ROT, b, c, digest
from ..routes import JACKET, LEAD, LOOP, corner, rear_fork
from .arm import HERE, SPLIT, seat_path
from .deliver import TAGS
from .harness import PORT, SERVICE, routes
from .verify import FASTENER


def data():
    schedule=json.loads((HERE/"checks.json").read_text(encoding="utf-8"))
    path=HERE/"split_docks.step"
    record=next(r for r in schedule["exports"] if r["file"]==path.name)
    if digest(path)!=record["sha256"]:
        raise ValueError("Regenerate the trial and its checks before updating the view")
    shapes={}
    for label,shape in c.leaves(path):
        k=label.split()[0]
        if k in shapes:
            raise ValueError(label)
        shapes[k]=dict(name=label.split(" · ",1)[-1],**b.mesh(shape))
    if len(shapes)!=record["parts"]:
        raise ValueError("Trial labels changed")
    alt=json.loads((HERE/"reserve.json").read_text(encoding="utf-8"))
    if (alt["baseline_sha256"]!=record["sha256"] or
        alt["alternative_sha256"]!=digest(HERE/"reserve.step")):
        raise ValueError("Regenerate reserve.py first")
    for label,shape in c.leaves(HERE/"reserve.step"):
        k=label.split()[0]
        shapes["park."+k]=dict(name=label,**b.mesh(shape))
    if len(shapes)!=record["parts"]+len(PORT)*2:
        raise ValueError("Expected one storage path per pin")
    sides={}
    for side,j in PORT.items():
        ports=[] if side=="rear" else [routes(side,i)["seat"].end.tolist() for i in (1,2)]
        # A sliding quarter bend ends before the fixed lead to the guide.
        first=seat_path(side)
        first.segments=first.segments[:2]
        sides[side]=dict(name=NAMES[side],angle=ROT[side],tag=TAGS[side],j=j,
                         pocket=schedule["assembly"][side]["pocket"],
                         fastener=int(FASTENER[side]),ports=ports,
                         mobile=first.samples().round(5).tolist(),
                         fixed=seat_path(side).samples()[len(first.samples()):].round(5).tolist())
    return dict(parts=shapes, sides=sides, rows=schedule["rows"],
                gauge=JACKET,lead=LEAD,split=SPLIT,loop=LOOP,service=SERVICE,
                a=corner("rear").end.tolist(), b=rear_fork().end.tolist())


def build():
    lib=c.HW/"scripts/viewer_lib"
    script="/*\n"+(lib/"three-LICENSE.txt").read_text(encoding="utf-8")+"\n*/\n"
    script+=(lib/"three.min.js").read_text(encoding="utf-8")
    template=(HERE/"index.in.html").read_text(encoding="utf-8")
    payload=json.dumps(data(),ensure_ascii=False,separators=(",",":"),allow_nan=False)
    html=template.replace("/*LIB*/",script).replace("/*DATA*/",payload)
    (HERE/"index.html").write_text(html,encoding="utf-8",newline="\n")


if __name__=="__main__":
    build()
