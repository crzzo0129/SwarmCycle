"""Tie slots for detachable leads and a removable service shelf on the crossbars."""
from archive.hardware.r1b_fit import core as c
from ..ring15.check import clean

b=c.b


def lead_slots(gate):
    for y in (-9,9):
        for z in (242,257):
            slot=c.fuse(c.box(89,y-1.35,z-.9,5,2.7,1.8),
                        *[c.cyl((89,y+s,z),b.X,.9,5) for s in (-1.35,1.35)])
            gate=c.cut(gate,slot)
    return clean(gate)


def design(items):
    # The original transverse beams have unused Ø4.2 bores, 6 mm deep.
    plate=c.fuse(c.box(-46,-55,308,92,30,2),c.box(-56,-45,308,112,10,2))
    out={}
    for x in (-52.5,52.5):
        plate=c.cut(plate,c.cyl((x,-40,307),b.Z,1.7,4))
        out[f'Aux M3x8 {x}']=c.fuse(c.cyl((x,-40,302),b.Z,1.5,8),
                                    c.cyl((x,-40,310),b.Z,2.75,3))
        out[f'Aux M3 threaded bush {x}']=b.ring((x,-40,302),b.Z,2.1,1.5,6)
    for x in (-36,-12,12,36):
        for y in (-51,-29):
            slot=c.fuse(c.box(x-1.4,y-1.1,307,2.8,2.2,4),
                        *[c.cyl((x+s,y,307),b.Z,1.1,4) for s in (-1.4,1.4)])
            plate=c.cut(plate,slot)
    out['Aux tie shelf']=clean(plate)
    return out,{}
