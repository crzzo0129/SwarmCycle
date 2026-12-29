"""Reference assembly placements. Rigid transform convention matches sw_api."""
from __future__ import annotations

from dataclasses import dataclass
from collections import Counter
import math

from . import wire
from ..arm import FASTENER, flange_bolts, m4_bearing
from ...geometry import ROT,world
from ...routes import loop


@dataclass(frozen=True)
class Item:
    key: str
    refs: tuple[str,...]
    xyz: tuple[float,float,float]
    yaw: float = 0.
    roll: float = 0.
    tag: str = ""

    def transform(self):
        return [*map(float,self.xyz),float(self.yaw),float(self.roll)]


def dock(side,local=False):
    rear = side=="rear"
    right = side=="right"
    tag = {"front":"F","rear":"B","left":"L","right":"R"}[side]
    station = 77 if side in ("left","right") else 90
    head = "MF-057" if rear else "MF-055" if side=="front" else "MF-054"
    i = int(FASTENER[side])
    items = []
    def add(key,source,x,y=0,z=0,reverse=False,flipped=False):
        # Right-hand mounting screws are symmetric; retain the original numbering.
        t = -1 if right and flipped else 1
        xyz = (x-station,t*y,t*z) if local else world(side,(x,t*y,t*z))
        yaw = (0. if local else ROT[side]) + (180. if reverse else 0.)
        items.append(Item(key,(str(source),),tuple(map(float,xyz)),yaw,
                          180. if right else 0.,tag))
    if rear:
        add("MF-056B","155",90.)
    add(head+"A",tag+".arm",128. if rear else station,flipped=True)
    add(head+"B",tag+".seat",139.5,flipped=True)
    for n,t in enumerate([16.,-16.],1):
        add("M3-INS",tag+f".insert{n}",139.6,t,t,flipped=True)
        add("M3-10",tag+f".bolt{n}",133.5,t,t,flipped=True)
    add("M4-08" if rear else "M4-10",i,m4_bearing(rear))
    for k,suffix in enumerate("ABC",1):
        add("P34-"+suffix,i+k,142.)
    if rear:
        add("MF-058A",157,128.)
        add("MF-059B",162,128.,0.,12.)
        add("MF-060R",163,128.,0.,-13.05)
    for ref,x,y,z in flange_bolts(side):
        add("M4-FL",ref,x,y,z,reverse=True)
    return items


def electronics():
    items = [Item("REF-M6",("42",),(0,0,295)),Item("REF-PCB",("B0",),(-22.5,45.3,275))]
    for n in range(4):
        z = 251.45+9.1*n
        items.extend([
            Item("REF-HDR",(f"B{96+n}",),(-67.9,44.8,z)),
            Item("REF-PLG",(f"B{105+3*n}",),(-79.5,39.4,z)),
            Item("REF-SCR",(f"B{103+3*n}",),(-73.8,34.3,z+1.75)),
            Item("REF-SCR",(f"B{104+3*n}",),(-73.8,34.3,z-1.75))])
    return items


def leads(reserve=False):
    items = []
    for key,side,pin in wire.singles():
        parts = ("cabin","tail") if side=="rear" else ("seat","link","cabin","tail")
        refs = tuple(key.replace("-",".")+"."+n for n in parts)
        right = side=="right"
        items.append(Item(key+("-S" if reserve else ""),refs,(0,0,295) if right else (0,0,0),
                          90 if right else 0,180 if right else 0))
    u = loop(0)
    dx,dy,_ = u.end-u.start
    items.extend([Item("J3-OUT",("rear.out",),(-139.5,0.,295.),180.),
                  Item("J3-U",("rear.loop",),tuple(map(float,u.start)),math.degrees(math.atan2(dy,dx))),
                  Item("J3-IN",("rear.in",),(-90,0.,295.),180.)])
    return items


def all_items(reserve=False):
    return sum([dock(k) for k in ("front","rear","left","right")],[])+electronics()+leads(reserve)


def check_manifest():
    from .catalog import catalogue
    counts = Counter(i.key for i in all_items())
    refs = [key for i in all_items() for key in i.refs]
    assert len(refs)==len(set(refs))==109 and len(all_items())==89
    assert not [(s.key,s.qty,counts[s.key]) for s in catalogue() if s.qty!=counts[s.key]]
    return counts

