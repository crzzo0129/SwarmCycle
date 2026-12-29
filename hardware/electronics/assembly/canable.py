"""CANable V1.0 edge clamp. Millimetres, in vehicle coordinates.

The product drawing supplies only length, width and length with terminal.
Slot locations, thickness and component envelopes are for physical trial.
"""
from .reference import c, clean

X, Y, Z = c.b.X, c.b.Y, c.b.Z
LENGTH, WIDTH, OVERALL = 54.5, 15.5, 63.5
THICKNESS = 1.6
TERMINAL = -36.0
USB = TERMINAL + OVERALL
LEFT = USB - LENGTH
CENTRE = 287.0
EDGE = CENTRE - WIDTH/2
END_PLAY, SIDE_PLAY = .25, .20
# Distances along the PCB from the USB end, estimated from the product photo.
NOTCH_U = (10.4, 41.)
SUPPORT_U = ((35.3, 37.7), (2., 6.))
HOLES = (-12.5, 19)
PREFIXES = ('CANable / ', 'CAN back liner ', 'CAN face liner ')


def module(new):
    pcb = c.box(LEFT,-32.6,EDGE,LENGTH,THICKNESS,WIDTH)
    for u in NOTCH_U:
        x = USB-u
        for sign in (-1,1):
            z = CENTRE + sign * (WIDTH/2-1.25)
            end = c.cyl((x,-33,z),Y,1.9,3)
            mouth = c.box(x-1.9,-33,z-2 if sign<0 else z,3.8,3,2)
            pcb = c.cut(pcb, c.fuse(end,mouth))
    new['CANable / board allowance'] = clean(pcb)
    new['CANable / plug allowance'] = c.box(TERMINAL,-46,280.5,18.5,13.4,13)
    for j in range(3):
        new['CANable / terminal '+str(j)] = c.cyl((-32,-47,287+(j-1)*3.81),Y,1.55,1)
    new['CANable / USB allowance'] = c.box(USB-7.5,-36.6,282.25,7.5,4,9.5)
    # The plug is a keepout, not an inferred dimension of the socket.
    new['CANable USB-C'] = clean(c.fuse(c.box(USB,-39.5,280.75,2.5,11,12.5),
                                         c.box(USB+2.5,-39.5,280,55-USB-2.5,11,14)))


def rail(new, side):
    # Keep the screw bosses on the original left-fork axes. The lips project
    # into full board edges away from the cutouts, already clear of solder.
    bottom = side == 'bottom'
    def block(x,y,z,w,t,h):
        return c.box(x,y,z if bottom else 2*CENTRE-z-h,w,t,h)

    x0 = LEFT-END_PLAY-2 if bottom else -16.5
    right = USB+END_PLAY
    floor = EDGE-SIDE_PLAY
    stock = block(x0,-34.5,275,right+1.5-x0,5,floor-275)
    if bottom:
        stock = c.fuse(stock,block(x0,-32.1,275,2,2.6,7.75))
    stock = c.fuse(stock,block(right,-32.1,275,1.5,2.6,5.35))
    for x,(u0,u1) in zip(HOLES,SUPPORT_U):
        a, w = USB-u1, u1-u0
        # Below the PCB edge the web can cross the notch, but the contact
        # lands themselves are offset from both screw centres.
        stock = c.fuse(stock,block(x-3,-43,275,6,10,floor-275),
                       block(a,-34.5,275,w,1.7,EDGE+1.25-275),
                       block(a,-30.7,275,w,1.2,EDGE+1.25-275))
        new[f'CAN back liner {side} {x}'] = block(a,-32.8,EDGE,w,.2,1.25)
        new[f'CAN face liner {side} {x}'] = block(a,-30.7-.15,EDGE,w,.15,1.25)
    return clean(stock)


def check(items):
    body = items['CANable / board allowance']
    pair = [items['CAN cradle '+s] for s in ('bottom','top')]
    for shape in pair:
        assert c.distance(shape,body) > .19
    for u0,u1 in SUPPORT_U:
        assert all(u1 < u-3 or u0 > u+3 for u in NOTCH_U)
    for k,pad in items.items():
        if k.startswith(('CAN back liner ','CAN face liner ')):
            assert c.distance(pad,pair[int(' top ' in k)]) < 1e-5
            assert abs(c.distance(pad,body) - (.15 if 'face' in k else 0.)) < 1e-5
    clearances = {name:round(min(c.distance(g,items[name]) for g in pair),4)
                  for name in ('CANable USB-C','CAN terminal','CANable / plug allowance',
                               'CANable / USB allowance','CANable / electronics')}
    assert min(clearances.values()) > .3, clearances
    return dict(pcb_mm=[LENGTH,WIDTH],with_terminal_mm=OVERALL,
                pcb_slot_mm=[LENGTH+2*END_PLAY,WIDTH+2*SIDE_PLAY],
                fork_pitch_mm=[31.5,16],assumed_thickness_mm=THICKNESS,
                assumed_notch_offsets_mm=list(NOTCH_U),contact_intervals_mm=SUPPORT_U,
                plug_clearance_mm=clearances,
                note='Only 54.5, 15.5 and 63.5 are specified. Check pads, solder and plugs in hand.')
